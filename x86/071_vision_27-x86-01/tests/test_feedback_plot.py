import importlib.util
import json
import math
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest


MODULE = Path(__file__).resolve().parents[1] / "tools" / "plot_feedback.py"
SPEC = importlib.util.spec_from_file_location("plot_feedback", MODULE)
feedback = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(feedback)


class FeedbackPlotTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def record(self, ms, fields):
        return {"host_receive_ns": 1_000_000_000 + int(ms * 1_000_000), "fields": fields}

    def actual(self, yaw, pitch=0):
        return {"project/feedback/valid": 1, "project/feedback/yaw": math.radians(yaw), "project/feedback/pitch": math.radians(pitch)}

    def transmitted(self, yaw, pitch=0, control=1):
        return {"project/tx/valid": 1, "project/tx/control": control,
                "project/tx/yaw": math.radians(yaw), "project/tx/pitch": math.radians(pitch),
                "project/tx/age_ms": 1, "project/comm/tx_enabled": 1}

    def analyze(self, records, **kwargs):
        path = self.root / "input.jsonl"
        path.write_text("".join(json.dumps(record) + "\n" for record in records), encoding="utf-8")
        return feedback.analyze(path, self.root, **kwargs)

    def test_numeric_influx_parser_preserves_measurement_and_escaped_keys(self):
        fields = feedback.parse_influx(b'vision/debug command_valid=1,cmd_yaw_rad=0.25\nproject/feedback valid=true,yaw=0.1,pitch=-0.2\nname\\ space key\\,one=4i,key\\=two=5\n')
        self.assertEqual(fields["vision/debug/command_valid"], 1)
        self.assertEqual(fields["project/feedback/pitch"], -.2)
        self.assertIs(fields["project/feedback/valid"], True)
        self.assertEqual(fields["name space/key,one"], 4)
        self.assertEqual(fields["name space/key=two"], 5)

    def test_parser_rejects_malformed_or_nonfinite_fields(self):
        for packet in (b'measurement', b'm a=nan', b'm a=inf', b'm unassigned', b'm a=nope'):
            with self.assertRaises(ValueError):
                feedback.parse_influx(packet)

    def test_wrapped_yaw_difference_and_unknown_pitch_remains_null(self):
        summary = self.analyze([self.record(0, self.actual(179, 3)), self.record(20, self.transmitted(-179, 4))])
        self.assertEqual(summary["matched_valid_fresh_snapshots"], 1)
        self.assertAlmostEqual(summary["metrics"]["yaw"]["absolute_error_median_deg"], 2)
        self.assertEqual(summary["metrics"]["pitch"]["n"], 0)
        self.assertIsNone(summary["metrics"]["pitch"]["absolute_error_median_deg"])
        self.assertIsNone(summary["delay_estimate_ms"])

    def test_pitch_error_requires_explicit_known_axis_sign(self):
        records = [self.record(0, self.actual(0, -4)), self.record(20, self.transmitted(0, 4))]
        self.assertAlmostEqual(self.analyze(records, pitch_sign="same")["metrics"]["pitch"]["absolute_error_median_deg"], 8)
        self.assertAlmostEqual(self.analyze(records, pitch_sign="opposite")["metrics"]["pitch"]["absolute_error_median_deg"], 0)

    def test_stale_and_explicit_invalid_feedback_are_never_zero_measurements(self):
        records = [self.record(0, self.actual(10)), self.record(150, self.transmitted(10)),
                   self.record(160, {"project/feedback/valid": 0}), self.record(170, self.transmitted(10))]
        summary = self.analyze(records)
        self.assertEqual(summary["matched_valid_fresh_snapshots"], 0)
        self.assertEqual(summary["stale_or_missing_feedback"], 2)
        self.assertIsNone(summary["metrics"]["yaw"]["absolute_error_p95_deg"])

    def test_control_invalid_and_blocked_windows_excluded(self):
        records = [self.record(0, self.actual(0)), self.record(1, {"project/comm/tx_blocked": 0}),
                   self.record(10, self.transmitted(1, control=0)),
                   self.record(20, {"project/comm/tx_blocked": 1}), self.record(25, self.transmitted(1))]
        summary = self.analyze(records)
        self.assertEqual(summary["invalid_control"], 1)
        self.assertEqual(summary["disabled_unknown_or_blocked_windows"], 1)
        self.assertEqual(summary["metrics"]["yaw"]["n"], 0)

    def test_fresh_debug_invalid_prevents_transmitted_error_inference(self):
        summary = self.analyze([self.record(0, self.actual(0)), self.record(1, {"vision/debug/command_valid": 0}),
                                self.record(2, self.transmitted(1))])
        self.assertEqual(summary["invalid_control"], 1)
        self.assertEqual(summary["matched_valid_fresh_snapshots"], 0)

    def test_constant_signal_is_insufficient_to_assess_following_or_delay(self):
        records = []
        for index in range(12):
            records.extend([self.record(index * 50, self.actual(5)), self.record(index * 50 + 1, self.transmitted(5))])
        summary = self.analyze(records)
        self.assertEqual(summary["matched_valid_fresh_snapshots"], 12)
        self.assertFalse(summary["varying_signal_evidence"])
        self.assertEqual(summary["following_assessment"], "insufficient_valid_varying_signal")
        self.assertIsNone(summary["delay_estimate_ms"])
        self.assertTrue((self.root / "feedback.csv").is_file())
        self.assertTrue((self.root / "feedback.html").is_file())

    def test_prepared_commands_alone_are_not_proof_of_transmission(self):
        summary = self.analyze([self.record(0, self.actual(5)),
                                self.record(1, {"vision/cmd_yaw": 5, "vision/cmd_pitch": 1, "vision/debug/command_valid": 1})])
        self.assertEqual(summary["transmitted_snapshots"], 0)
        self.assertEqual(summary["matched_valid_fresh_snapshots"], 0)

    def test_wrap_crossing_small_motion_does_not_look_like_full_rotation(self):
        records = []
        for index in range(12):
            angle = 179 if index % 2 == 0 else -179
            records.extend([self.record(index * 50, self.actual(angle)), self.record(index * 50 + 1, self.transmitted(angle))])
        summary = self.analyze(records)
        self.assertEqual(summary["matched_valid_fresh_snapshots"], 12)
        self.assertFalse(summary["varying_signal_evidence"])

    def test_udp_capture_numeric_protocol_and_bind_failure_without_takeover(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
            reserved.bind(("127.0.0.1", 0))
            port = reserved.getsockname()[1]
            with self.assertRaises(RuntimeError):
                feedback.capture_udp(self.root / "blocked", .1, port)
            self.assertEqual(json.loads((self.root / "blocked" / "capture_status.json").read_text())["finish_state"], "failed")
        def sender():
            time.sleep(.05)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as outgoing:
                outgoing.sendto(b'project/feedback valid=1,yaw=0.1,pitch=0.2', ("127.0.0.1", port))
                outgoing.sendto(b'not valid line protocol', ("127.0.0.1", port))
        thread = threading.Thread(target=sender)
        thread.start()
        target = feedback.capture_udp(self.root / "captured", .25, port)
        thread.join()
        status = json.loads((self.root / "captured" / "capture_status.json").read_text())
        self.assertEqual(status["packets_received"], 2)
        self.assertEqual(status["records_written"], 1)
        self.assertEqual(status["parse_failures"], 1)
        self.assertIsNone(status["packet_loss"])
        fields = json.loads(target.read_text())["fields"]
        self.assertEqual(fields["project/feedback/yaw"], .1)

    def test_from_run_sorts_original_host_times_and_deduplicates_snapshots(self):
        run_dir = self.root / "run"
        run_dir.mkdir()
        communication = {"elapsed_s": .1, "feedback": {"valid": 1, "yaw": .1, "pitch": -.2},
                         "tx": {"valid": 1, "control": 1, "yaw": .1, "pitch": -.2, "age_ms": 1}, "comm": {"tx_enabled": 1}}
        frames = [{"communication": communication, "communication_snapshot_observed_host_ns": 200_000_000,
                   "command_snapshot": {"generated_host_steady_ns": 199_000_000, "control": True, "yaw_rad": .1, "pitch_rad": -.2}},
                  {"communication": communication, "communication_snapshot_observed_host_ns": 210_000_000,
                   "command_snapshot": {"generated_host_steady_ns": 199_000_000, "control": True, "yaw_rad": .1, "pitch_rad": -.2}}]
        (run_dir / "frames.jsonl").write_text("".join(json.dumps(f) + "\n" for f in frames), encoding="utf-8")
        target, provenance = feedback.from_run(run_dir, self.root / "converted")
        records = [json.loads(line) for line in target.read_text().splitlines()]
        self.assertEqual(len(records), 2)
        self.assertEqual([r["host_receive_ns"] for r in records], [199_000_000, 200_000_000])
        self.assertEqual(records[-1]["fields"]["project/feedback/yaw"], .1)
        summary = feedback.analyze(target, self.root / "converted", provenance=provenance)
        self.assertEqual(summary["matched_valid_fresh_snapshots"], 1)
        self.assertIn("first host observation", summary["time_semantics"])


if __name__ == "__main__":
    unittest.main()
