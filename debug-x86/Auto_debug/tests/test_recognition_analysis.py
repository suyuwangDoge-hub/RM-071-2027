import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


MODULE = Path(__file__).resolve().parents[1] / "tools" / "analyze_recognition.py"
SPEC = importlib.util.spec_from_file_location("analyze_recognition", MODULE)
analysis = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(analysis)


class RecognitionAnalysisTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        (self.root / "run.json").write_text(json.dumps({"run_id": "test", "effective_parameters": {"exposure_ms": 2}}), encoding="utf-8")
        (self.root / "status.json").write_text("{}", encoding="utf-8")
        (self.root / "video_index.jsonl").write_text("", encoding="utf-8")

    def frames(self, records, suffix=""):
        (self.root / "frames.jsonl").write_text("".join(json.dumps(record) + "\n" for record in records) + suffix, encoding="utf-8")

    def frame(self, fid, t, scores=(), nms=None):
        return {"type": "frame", "frame_id": fid, "time_s": t,
                "detections": [{"yolo_score": s, "corner_scores": None} for s in scores],
                "detector": {"counts": {"nms_keep": len(scores) if nms is None else nms, "valid_armors": len(scores)},
                             "timing_ms": {"inference": fid + 1}},
                "timings_ms": {"detect": fid + 2, "image_age": None}}

    def load(self, window=10):
        data = analysis.Analysis(self.root, window)
        self.addCleanup(data.close)
        return data

    def test_empty_frames_do_not_become_zero_scores_or_corner_scores(self):
        self.frames([self.frame(0, 0, [.8, 1]), self.frame(1, 1), self.frame(2, 2, [.9])])
        summary = self.load().summary()
        scores = summary["overall"]["metrics"]["score.retained_objectness"]
        self.assertEqual(scores["n"], 3)
        self.assertAlmostEqual(scores["median"], .9)
        self.assertAlmostEqual(scores["p10"], .82)
        self.assertEqual(summary["overall"]["metrics"]["score.independent_corner"]["n"], 0)
        self.assertIsNone(summary["overall"]["metrics"]["score.independent_corner"]["median"])
        self.assertEqual(summary["overall"]["ratios"]["yolo_empty"]["denominator"], 3)
        self.assertAlmostEqual(summary["overall"]["ratios"]["yolo_empty"]["value"], 1 / 3)
        self.assertIsNone(summary["overall"]["ratios"]["tracker_empty"])

    def test_windows_and_exact_interpolated_tail_latency(self):
        self.frames([self.frame(0, 0, [.8]), self.frame(1, 1, [.9]), self.frame(2, 10, [1])])
        summary = self.load(10).summary()
        windows = summary["windows"]
        self.assertEqual([w["processed_logged_frames"] for w in windows], [2, 1])
        self.assertAlmostEqual(windows[0]["metrics"]["score.retained_objectness"]["median"], .85)
        latency = summary["overall"]["metrics"]["timing_ms.detect"]
        self.assertEqual(latency["n"], 3)
        self.assertAlmostEqual(latency["p95"], 3.9)
        self.assertEqual(latency["max"], 4)
        self.assertNotIn("timing_ms.image_age", summary["overall"]["metrics"])

    def test_recovers_partial_line_but_marks_incomplete_and_rejects_duplicates(self):
        self.frames([self.frame(0, 0), self.frame(0, 0)], '{"frame_id":1,')
        summary = self.load().summary()
        self.assertEqual(summary["overall"]["processed_logged_frames"], 1)
        self.assertEqual(summary["finish_state"], "incomplete_or_running")
        problems = summary["recovery_problems"]
        self.assertEqual(len(problems), 2)
        self.assertEqual(problems[-1]["reason"], "invalid_or_partial_json")
        self.assertFalse(problems[-1]["newline_present"])
        self.assertIsNone(summary["coverage"]["log_dropped"])

    def test_missing_frame_gap_cannot_extend_a_continuous_empty_interval(self):
        self.frames([self.frame(0, 0), self.frame(1, 1), self.frame(3, 10), self.frame(4, 11), self.frame(5, 12, [.9])])
        self.assertEqual(self.load().summary()["overall"]["longest_empty_s"]["yolo"], 2)

    def test_capture_denominator_and_queue_losses_require_actual_counters(self):
        self.frames([self.frame(0, 0, [.9])])
        status = {"processed_frames": 2, "submitted": 2, "written": 1, "dropped": 1,
                  "camera_stats": {"sdk_read_attempts": 20, "sdk_read_failures": 3,
                                   "captured_frames": 15, "image_conversion_failures": 2,
                                   "queue_dropped_frames": 4, "queue_policy": "drop_newest"}}
        (self.root / "status.json").write_text(json.dumps(status), encoding="utf-8")
        coverage = self.load().summary()["coverage"]
        self.assertEqual(coverage["capture_failure_ratio"]["denominator"], 18)
        self.assertAlmostEqual(coverage["capture_failure_ratio"]["value"], 3 / 18)
        self.assertEqual(coverage["logged_fraction"]["value"], .5)
        self.assertEqual(coverage["camera_queue_dropped_frames"], 4)
        self.assertEqual(coverage["camera_queue_policy"], "drop_newest")
        self.assertEqual(coverage["image_conversion_failures"], 2)

    def test_baseline_diff_distinguishes_absent_parameter_from_null(self):
        changes = analysis.parameter_changes({"camera": {"gain": None}}, {"camera": {"exposure_ms": 2}})
        self.assertEqual(len(changes), 2)
        gain = next(c for c in changes if c["parameter"] == "camera.gain")
        self.assertTrue(gain["old_present"])
        self.assertFalse(gain["new_present"])

    def test_index_rejects_paths_outside_run_and_detects_missing_logs(self):
        self.frames([self.frame(0, 0)])
        entries = [{"frame_id": 0, "segment": "../outside.avi", "video_frame": 0},
                   {"frame_id": 0, "segment": "raw_000.avi", "video_frame": 0},
                   {"frame_id": 2, "segment": "raw_000.avi", "video_frame": 2}]
        (self.root / "video_index.jsonl").write_text("".join(json.dumps(v) + "\n" for v in entries), encoding="utf-8")
        summary = self.load().summary()
        self.assertEqual(summary["video_alignment"]["indexed_frames"], 2)
        self.assertEqual(summary["video_alignment"]["indexed_without_frame_log"], 1)
        self.assertFalse(summary["video_alignment"]["segments"][0]["contiguous_from_zero"])
        self.assertEqual(summary["recovery_problems"][0]["reason"], "unsafe_segment_path")

    def test_roi_evidence_required_for_exposure_suggestion_and_html_escapes(self):
        frame = self.frame(0, 0, [.9])
        frame["image_quality"] = {"full": {"mean": 250, "bright_fraction": .9, "laplacian_variance": 2}, "roi": []}
        self.frames([frame])
        data = self.load()
        suggestions = analysis.recommendations(data)
        self.assertFalse(any("exposure" in s.get("action", "") for s in suggestions))
        summary = data.summary()
        summary["run_id"] = '<script>alert("x")</script>'
        analysis.render_report(data, summary, self.root)
        report = (self.root / "report.html").read_text(encoding="utf-8")
        self.assertNotIn("<script>", report)
        self.assertIn("&lt;script&gt;", report)
        self.assertIn('id="frame-0"', report)

    def test_rejects_bad_window(self):
        for window in (0, -1, float("nan")):
            with self.assertRaises(ValueError):
                analysis.Analysis(self.root, window)

    def test_score_image_association_excludes_empty_detection_frames(self):
        frames = [self.frame(0, 0, [.8]), self.frame(1, 1), self.frame(2, 2, [1])]
        for frame, value in zip(frames, (.1, 1, .3)):
            frame["image_quality"] = {"full": {"bright_fraction": value}, "roi": []}
        self.frames(frames)
        associations = self.load().summary()["score_image_associations"]
        self.assertEqual(associations["full_bright_fraction"]["n"], 2)
        self.assertAlmostEqual(associations["full_bright_fraction"]["pearson_r"], 1)
        self.assertIsNone(associations["armor_roi_bright_fraction"]["pearson_r"])

    def test_existing_pipeline_scope_and_tracker_validity_are_observed(self):
        (self.root / "run.json").write_text(json.dumps({"run_id": "follow", "pipeline": "existing_multithread_follow_observed",
            "unavailable": {"device_clock_alignment": "unverified"}}), encoding="utf-8")
        frames = [self.frame(0, 0, [.9]), self.frame(1, 1), self.frame(2, 2)]
        frames[0]["tracker"] = {"debug": {"target_valid": True}, "nis": 2.5}
        frames[1]["tracker"] = {"debug": {"target_valid": False}, "nees": 999}
        self.frames(frames)
        summary = self.load().summary()
        self.assertEqual(summary["scope"], "existing_multithread_follow_observed")
        self.assertTrue(summary["existing_tracker_fields_recorded"])
        self.assertEqual(summary["overall"]["ratios"]["tracker_empty"]["denominator"], 2)
        self.assertEqual(summary["overall"]["ratios"]["tracker_empty"]["value"], .5)
        self.assertEqual(summary["overall"]["metrics"]["existing_tracker.nis"]["median"], 2.5)
        self.assertNotIn("existing_tracker.nees", summary["overall"]["metrics"])

    def test_partial_status_metadata_recovers_existing_frame_records(self):
        self.frames([self.frame(0, 0, [.9])])
        (self.root / "status.json").write_text('{"finish_state":', encoding="utf-8")
        summary = self.load().summary()
        self.assertEqual(summary["overall"]["processed_logged_frames"], 1)
        self.assertFalse(summary["log_integrity_complete"])
        self.assertEqual(summary["recovery_problems"][0]["file"], "status.json")

    def test_cli_writes_summary_html_and_baseline_comparison(self):
        self.frames([self.frame(0, 0, [.9]), self.frame(1, 1)])
        result = subprocess.run([sys.executable, str(MODULE), str(self.root), "--window=1", "--baseline=" + str(self.root)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        summary = json.loads((self.root / "summary.json").read_text(encoding="utf-8"))
        self.assertEqual(summary["overall"]["processed_logged_frames"], 2)
        self.assertEqual(summary["baseline_comparison"]["parameter_changes"], [])
        self.assertEqual(summary["baseline_comparison"]["ratios"]["yolo_empty"]["delta"], 0)
        self.assertTrue((self.root / "report.html").is_file())

    def test_video_decode_alignment_and_overlay_when_opencv_available(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest("OpenCV Python bindings unavailable; base reporting has no dependency on them")
        writer = cv2.VideoWriter(str(self.root / "raw_000.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 10, (80, 60))
        if not writer.isOpened():
            self.skipTest("MJPG encoder unavailable")
        try:
            for i in range(3):
                writer.write(np.full((60, 80, 3), i * 60, dtype=np.uint8))
        finally:
            writer.release()
        self.frames([self.frame(i, i / 10, [.9]) for i in range(3)])
        entries = [{"segment": "raw_000.avi", "video_frame": i, "frame_id": i} for i in range(3)]
        (self.root / "video_index.jsonl").write_text("".join(json.dumps(e) + "\n" for e in entries), encoding="utf-8")
        data = self.load()
        verified = analysis.verify_video(data, self.root, overlay=True)
        self.assertTrue(verified["decode_verified"])
        self.assertEqual(verified["segments"][0]["decoded_frames"], 3)
        self.assertTrue((self.root / "overlay_raw_000.avi").is_file())
        data.db.execute("INSERT INTO video VALUES(?,?,?)", ("raw_000.avi", 3, 3))
        self.assertFalse(analysis.verify_video(data, self.root)["decode_verified"])


if __name__ == "__main__":
    unittest.main()
