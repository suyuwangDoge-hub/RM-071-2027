#!/usr/bin/env python3
"""Recover recognition-only run statistics and a frame-linked HTML report.

Only --verify-video/--overlay require OpenCV's Python bindings. Quantile samples
and frame details live in a temporary SQLite database, not an unbounded list.
"""

import argparse
import html
import json
import math
import os
from pathlib import Path
import sqlite3


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def read_json(path, problems):
    if not path.exists():
        problems.append({"file": path.name, "reason": "missing"})
        return {}
    try:
        with path.open(encoding="utf-8") as stream:
            value = json.load(stream)
        if not isinstance(value, dict):
            raise ValueError("metadata must be an object")
        return value
    except (OSError, UnicodeError, ValueError):
        problems.append({"file": path.name, "reason": "invalid_or_partial_json"})
        return {}


def json_lines(path, problems):
    if not path.exists():
        problems.append({"file": path.name, "reason": "missing"})
        return
    with path.open(encoding="utf-8", errors="replace") as stream:
        for line_no, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                value = json.loads(line)
                if not isinstance(value, dict):
                    raise ValueError("record must be an object")
                yield value
            except (ValueError, TypeError):
                problems.append({"file": path.name, "line": line_no,
                                 "reason": "invalid_or_partial_json", "newline_present": line.endswith("\n")})


def percentile(sorted_values, quantile):
    if not sorted_values:
        return None
    position = (len(sorted_values) - 1) * quantile
    low, high = math.floor(position), math.ceil(position)
    return sorted_values[low] + (sorted_values[high] - sorted_values[low]) * (position - low)


def ratio(numerator, denominator, definition):
    return {"numerator": numerator, "denominator": denominator,
            "value": numerator / denominator if denominator else None, "definition": definition}


def flatten(value, prefix=""):
    result = {}
    if isinstance(value, dict):
        for key, child in value.items():
            result.update(flatten(child, f"{prefix}.{key}" if prefix else str(key)))
    else:
        result[prefix] = value
    return result


def parameter_changes(before, after):
    before, after = flatten(before), flatten(after)
    return [{"parameter": key, "old": before.get(key), "new": after.get(key),
             "old_present": key in before, "new_present": key in after}
            for key in sorted(before.keys() | after.keys()) if before.get(key) != after.get(key)
            or (key in before) != (key in after)]


class Analysis:
    def __init__(self, run_dir, window=10):
        if not number(window) or window <= 0:
            raise ValueError("window must be finite and positive")
        self.root, self.window = Path(run_dir).resolve(), window
        self.problems = []
        self.run = read_json(self.root / "run.json", self.problems)
        self.status = read_json(self.root / "status.json", self.problems)
        self.db = sqlite3.connect("")
        self.db.executescript("""
            PRAGMA temp_store=FILE;
            CREATE TABLE frames(frame_id INTEGER PRIMARY KEY, t REAL, bucket INTEGER,
                nms INTEGER, valid INTEGER, target INTEGER, score REAL, bright REAL, mean REAL, blur REAL, detail TEXT);
            CREATE TABLE samples(metric TEXT, bucket INTEGER, value REAL);
            CREATE TABLE video(segment TEXT, video_frame INTEGER, frame_id INTEGER,
                PRIMARY KEY(segment,video_frame));
        """)
        self.last_camera = {}
        self.load()

    def close(self):
        self.db.close()

    def sample(self, metric, value, bucket):
        if number(value):
            self.db.executemany("INSERT INTO samples VALUES(?,?,?)", [(metric, -1, value), (metric, bucket, value)])

    def load(self):
        for frame in json_lines(self.root / "frames.jsonl", self.problems):
            if frame.get("type", "frame") != "frame":
                continue
            frame_id, t = frame.get("frame_id"), frame.get("time_s")
            if not isinstance(frame_id, int) or isinstance(frame_id, bool) or frame_id < 0 or not number(t) or t < 0:
                self.problems.append({"file": "frames.jsonl", "reason": "invalid_frame_id_or_time"})
                continue
            bucket = math.floor(t / self.window)
            detections = frame.get("detections") or []
            detector = frame.get("detector") or {}
            quality_container = frame.get("image_quality") or {}
            if not isinstance(detections, list) or any(not isinstance(d, dict) for d in detections) or not isinstance(detector, dict) or not isinstance(quality_container, dict):
                self.problems.append({"file": "frames.jsonl", "reason": "invalid_frame_shape", "frame_id": frame_id})
                continue
            counts = detector.get("counts") or {}
            if not isinstance(counts, dict) or not isinstance(quality_container.get("full") or {}, dict):
                self.problems.append({"file": "frames.jsonl", "reason": "invalid_counts_or_quality", "frame_id": frame_id})
                continue
            nms = counts.get("nms_keep", counts.get("nms_kept"))
            valid = counts.get("valid_armors", counts.get("kept", len(detections)))
            quality = quality_container.get("full") or {}
            scores = sorted(d["yolo_score"] for d in detections if number(d.get("yolo_score")))
            tracker = frame.get("tracker") or {}
            target = (tracker.get("debug") or {}).get("target_valid") if isinstance(tracker, dict) else None
            target = int(target) if isinstance(target, bool) or target in (0, 1) else None
            try:
                self.db.execute("INSERT INTO frames VALUES(?,?,?,?,?,?,?,?,?,?,?)", (
                    frame_id, t, bucket, nms if number(nms) else None, valid if number(valid) else None, target,
                    percentile(scores, .5), quality.get("bright_fraction"), quality.get("mean"),
                    quality.get("laplacian_variance"), json.dumps(frame, allow_nan=False)))
            except (sqlite3.IntegrityError, ValueError):
                self.problems.append({"file": "frames.jsonl", "reason": "duplicate_or_nonfinite_frame", "frame_id": frame_id})
                continue
            for score in scores:
                self.sample("score.retained_objectness", score, bucket)
            for detection in detections:
                for score in detection.get("corner_scores") or []:
                    self.sample("score.independent_corner", score, bucket)
            for candidate in detector.get("candidates") or []:
                self.sample("score.logged_objectness_candidates", candidate.get("objectness", candidate.get("yolo_score")), bucket)
            for name, value in (frame.get("timings_ms") or {}).items():
                self.sample("timing_ms." + name, value, bucket)
            for name, value in (detector.get("timing_ms") or detector.get("timings_ms") or {}).items():
                self.sample("timing_ms.detector_" + name, value, bucket)
            if isinstance(tracker, dict):
                for name in ("residual_yaw", "residual_pitch", "residual_distance", "residual_angle", "nis"):
                    self.sample("existing_tracker." + name, tracker.get(name), bucket)
            for name, value in quality.items():
                self.sample("image.full." + name, value, bucket)
            for region in (frame.get("image_quality") or {}).get("roi") or []:
                for name, value in (region.get("metrics") or {}).items():
                    self.sample("image." + region.get("region", "armor") + "." + name, value, bucket)
            self.last_camera = frame.get("camera") or self.last_camera
        for entry in json_lines(self.root / "video_index.jsonl", self.problems):
            segment, index, frame_id = entry.get("segment"), entry.get("video_frame"), entry.get("frame_id")
            if not isinstance(segment, str) or not isinstance(index, int) or index < 0 or not isinstance(frame_id, int):
                self.problems.append({"file": "video_index.jsonl", "reason": "invalid_index_record"})
                continue
            path = (self.root / segment).resolve()
            if not path.is_relative_to(self.root):
                self.problems.append({"file": "video_index.jsonl", "reason": "unsafe_segment_path"})
                continue
            try:
                self.db.execute("INSERT INTO video VALUES(?,?,?)", (segment, index, frame_id))
            except sqlite3.IntegrityError:
                self.problems.append({"file": "video_index.jsonl", "reason": "duplicate_video_index"})
        self.db.executescript("CREATE INDEX samples_order ON samples(metric,bucket,value); CREATE INDEX video_frame_id ON video(frame_id);")
        self.db.commit()

    def metric(self, metric, bucket=-1):
        count, maximum = self.db.execute("SELECT COUNT(*),MAX(value) FROM samples WHERE metric=? AND bucket=?", (metric, bucket)).fetchone()
        result = {"n": count, "p10": None, "median": None, "p95": None, "max": maximum}
        if count:
            for key, q in (("p10", .1), ("median", .5), ("p95", .95)):
                pos = (count - 1) * q
                values = [r[0] for r in self.db.execute("SELECT value FROM samples WHERE metric=? AND bucket=? ORDER BY value LIMIT 2 OFFSET ?", (metric, bucket, math.floor(pos)))]
                result[key] = values[0] + (values[-1] - values[0]) * (pos - math.floor(pos))
        return result

    def scope(self, bucket=-1):
        where, parameters = ("", ()) if bucket == -1 else (" WHERE bucket=?", (bucket,))
        n, nms_n, empty_nms, valid_n, empty_valid, target_n, empty_target = self.db.execute(
            "SELECT COUNT(*),COUNT(nms),SUM(nms=0),COUNT(valid),SUM(valid=0),COUNT(target),SUM(target=0) FROM frames" + where, parameters).fetchone()
        metrics = {row[0]: self.metric(row[0], bucket) for row in self.db.execute("SELECT DISTINCT metric FROM samples WHERE bucket=?", (bucket,))}
        for key in ("score.retained_objectness", "score.independent_corner"):
            metrics.setdefault(key, {"n": 0, "p10": None, "median": None, "p95": None, "max": None})
        return {"processed_logged_frames": n, "metrics": metrics,
                "ratios": {"yolo_empty": ratio(empty_nms or 0, nms_n, "frames with zero post-NMS candidates / logged processed frames with available NMS count"),
                           "retained_empty": ratio(empty_valid or 0, valid_n, "frames with zero retained armors / logged processed frames with available retained count"),
                           "tracker_empty": ratio(empty_target or 0, target_n, "frames with existing tracker target_valid=false / logged frames with recorded tracker validity") if target_n else None},
                "longest_empty_s": {"yolo": self.longest_empty("nms", bucket), "retained": self.longest_empty("valid", bucket), "tracker": self.longest_empty("target", bucket)}}

    def longest_empty(self, column, bucket=-1):
        where, args = ("", ()) if bucket == -1 else (" WHERE bucket=?", (bucket,))
        start = previous_id = previous_t = None
        maximum = 0.0
        available = False
        for frame_id, t, count in self.db.execute(f"SELECT frame_id,t,{column} FROM frames" + where + " ORDER BY t,frame_id", args):
            if previous_id is not None and frame_id != previous_id + 1:
                if start is not None:
                    maximum = max(maximum, previous_t - start)
                start = None
            available = available or count is not None
            if count == 0:
                start = t if start is None else start
            else:
                if start is not None:
                    maximum = max(maximum, (t if count is not None else previous_t) - start)
                start = None
            previous_id, previous_t = frame_id, t
        if start is not None:
            maximum = max(maximum, previous_t - start)
        return maximum if available else None

    def summary(self):
        camera = self.status.get("camera_stats") or self.last_camera
        failures, captured = camera.get("sdk_read_failures"), camera.get("captured_frames")
        capture_ratio = ratio(failures, failures + captured, "SDK failed buffer acquisitions / completed SDK buffer acquisitions (failed + successful; excludes in-flight attempt)") if number(failures) and number(captured) else None
        overall = self.scope()
        index_count, missing_logs = self.db.execute("SELECT COUNT(*),SUM(frames.frame_id IS NULL) FROM video LEFT JOIN frames USING(frame_id)").fetchone()
        indexed_segments = []
        for segment, count, low, high in self.db.execute("SELECT segment,COUNT(*),MIN(video_frame),MAX(video_frame) FROM video GROUP BY segment"):
            indexed_segments.append({"segment": segment, "indexed_frames": count, "contiguous_from_zero": low == 0 and high == count - 1})
        processed_total = self.status.get("processed_frames")
        return {"schema": "recognition_summary_v1", "run_id": self.run.get("run_id"), "window_s": self.window,
                "finish_state": self.status.get("finish_state", "incomplete_or_running"),
                "recording_claimed_complete": self.status.get("complete"), "recovery_problems": self.problems,
                "log_integrity_complete": self.status.get("complete") is True and not self.problems and self.status.get("written") == overall["processed_logged_frames"],
                "scope": self.run.get("pipeline", "visual_recognition_only"),
                "existing_tracker_fields_recorded": self.db.execute("SELECT COUNT(target) FROM frames").fetchone()[0] > 0,
                "score_objects": {"retained_objectness": "all retained detection boxes; empty frames excluded",
                    "logged_objectness_candidates": "logged candidates after objectness gate; may be capped, not all network rows",
                    "independent_corner": "independent corner scores only; unavailable for the current YOLOV5 output"},
                "overall": overall,
                "score_image_associations": {name: self.correlation(expression) for name, expression in {
                    "full_bright_fraction": "bright", "full_mean": "mean", "full_laplacian_variance": "blur",
                    "armor_roi_bright_fraction": "(SELECT AVG(json_extract(value,'$.metrics.bright_fraction')) FROM json_each(json_extract(detail,'$.image_quality.roi')) WHERE json_extract(value,'$.region')='armor')"}.items()},
                "windows": [{"start_s": bucket * self.window, "end_s": (bucket + 1) * self.window, **self.scope(bucket)} for bucket, in self.db.execute("SELECT DISTINCT bucket FROM frames ORDER BY bucket")],
                "coverage": {"processed_frames_reported": processed_total, "logged_frames": overall["processed_logged_frames"],
                    "logged_fraction": ratio(overall["processed_logged_frames"], processed_total, "logged processed frames / runtime processed frames") if number(processed_total) else None,
                    "submitted": self.status.get("submitted"), "written": self.status.get("written"), "log_dropped": self.status.get("dropped"),
                    "video_submitted_to_encoder": self.status.get("video_written"), "video_dropped": self.status.get("video_dropped"),
                    "errors": self.status.get("errors"), "camera_queue_dropped_frames": camera.get("queue_dropped_frames"),
                    "camera_queue_policy": camera.get("queue_policy"),
                    "image_conversion_failures": camera.get("image_conversion_failures"),
                    "capture_failure_ratio": capture_ratio},
                "video_alignment": {"indexed_frames": index_count, "indexed_without_frame_log": missing_logs or 0,
                    "segments": indexed_segments, "decode_verified": False},
                "unavailable": {**(self.run.get("unavailable") or {}), "nees": "no ground truth", "corner_confidence": "model has no independent corner confidence",
                    "physical_control_execution": "not verified by host communication snapshots"},
                "limitations": ["Empty frame ratios are not miss rates or accuracy without labeled truth.",
                    "Recorded observations can be biased by queue or logging drops; inspect coverage first.",
                    "Longest empty intervals stop at missing frame IDs; they do not infer unrecorded frames.",
                    "Camera host arrival timestamps are not calibrated exposure timestamps.",
                    "Raw video is full-frame camera output before overlays, encoded with lossy MJPG.",
                    "Existing tracker/communication fields, when recorded, are observations; this report does not validate physical control execution."]}

    def correlation(self, expression):
        n, sx, sy, sxx, syy, sxy = self.db.execute(f"""WITH paired AS (
            SELECT score AS x,{expression} AS y FROM frames WHERE score IS NOT NULL)
            SELECT COUNT(*),SUM(x),SUM(y),SUM(x*x),SUM(y*y),SUM(x*y)
            FROM paired WHERE y IS NOT NULL""").fetchone()
        coefficient = None
        if n >= 2:
            denominator = max(n * sxx - sx * sx, 0) * max(n * syy - sy * sy, 0)
            if denominator > 0:
                coefficient = max(-1, min(1, (n * sxy - sx * sy) / math.sqrt(denominator)))
        return {"n": n, "pearson_r": coefficient,
                "objects": "per-frame retained-box objectness median paired with image metric; empty detections excluded",
                "interpretation": "association only; scene, selection and queue losses may confound it"}

    def frame_samples(self, limit=1000):
        count = self.db.execute("SELECT COUNT(*) FROM frames").fetchone()[0]
        stride = max(1, math.ceil(count / limit))
        return list(self.db.execute("""SELECT frame_id,t,score,nms,valid,mean,bright,blur,
            json_extract(detail,'$.timings_ms.detect'),json_extract(detail,'$.detector.timing_ms.inference'),
            json_extract(detail,'$.timings_ms.image_age'),
            (SELECT AVG(json_extract(value,'$.metrics.bright_fraction'))
             FROM json_each(json_extract(detail,'$.image_quality.roi'))
             WHERE json_extract(value,'$.region')='armor')
            FROM frames WHERE rowid % ?=0 ORDER BY t LIMIT ?""", (stride, limit)))


def compare(baseline, candidate, baseline_run, candidate_run):
    old, new = baseline_run.get("effective_parameters", {}), candidate_run.get("effective_parameters", {})
    changes = parameter_changes(old, new)
    metrics = {}
    for key, value in candidate["overall"]["metrics"].items():
        before = baseline["overall"]["metrics"].get(key, {}).get("median")
        after = value.get("median")
        metrics[key] = {"baseline_median": before, "candidate_median": after,
                        "delta": after - before if number(before) and number(after) else None}
    ratios = {}
    for key, value in candidate["overall"]["ratios"].items():
        before = (baseline["overall"]["ratios"].get(key) or {}).get("value")
        after = (value or {}).get("value")
        ratios[key] = {"baseline": before, "candidate": after, "delta": after - before if number(before) and number(after) else None}
    return {"baseline_run_id": baseline.get("run_id"), "parameter_changes": changes, "metrics": metrics, "ratios": ratios,
            "comparability": {key: {"baseline": baseline_run.get(key, old.get(key)), "candidate": candidate_run.get(key, new.get(key))}
                              for key in ("model_hashes", "device", "source_kind", "pipeline")},
            "limitations": "Parameter/metric differences are associations, not causal proof. Use the same labeled video or matched scene and one changed factor; recording-mode changes affect performance."}


def plot_svg(rows, index, label):
    points = [(r[0], r[1], r[index]) for r in rows if number(r[index])]
    if not points:
        return f"<p>{html.escape(label)}: unavailable</p>"
    left, right = min(p[1] for p in points), max(p[1] for p in points)
    low, high = min(p[2] for p in points), max(p[2] for p in points)
    project = lambda t, value: (45 + 900 * (t - left) / max(right - left, .001), 150 - 120 * (value - low) / max(high - low, .001))
    coords = [project(t, value) for _, t, value in points]
    line = " ".join(f"{x:.2f},{y:.2f}" for x, y in coords)
    dots = "".join(f'<a href="#frame-{fid}"><circle cx="{x:.2f}" cy="{y:.2f}" r="2.5"><title>frame={fid}, t={t:.4f}s, value={value:.5g}</title></circle></a>'
                   for (fid, t, value), (x, y) in zip(points, coords))
    return f'<h3>{html.escape(label)}</h3><svg viewBox="0 0 1000 180" role="img" aria-label="{html.escape(label)}"><text x="5" y="20">{high:.5g}</text><text x="5" y="160">{low:.5g}</text><polyline points="{line}" fill="none" stroke="#0075b8" stroke-width="1.5"/>{dots}<text x="45" y="178">{left:.3f}s</text><text x="890" y="178">{right:.3f}s</text></svg>'


def recommendations(analysis):
    result = []
    evidence = {"clipped": [], "dark": []}
    for frame_id, t, detail in analysis.db.execute("SELECT frame_id,t,detail FROM frames ORDER BY t"):
        for region in (json.loads(detail).get("image_quality") or {}).get("roi") or []:
            metrics = region.get("metrics") or {}
            bright, dark, median = metrics.get("bright_fraction"), metrics.get("dark_fraction"), metrics.get("p50")
            category = "clipped" if number(bright) and bright > .05 else "dark" if number(dark) and dark > .5 and number(median) and median < 30 else None
            if category and len(evidence[category]) < 3:
                evidence[category].append({"frame_id": frame_id, "time_s": t, "detection_id": region.get("detection_id"),
                                           "region": region.get("region"), "metrics": metrics})
    for category, action in (("clipped", "Inspect linked ROI frames. If clipping is confirmed, compare exposure -10% to -20% with gain fixed in the same scene; evaluate corner repeatability, visible structure and labeled detection errors, not confidence alone."),
                             ("dark", "Inspect linked ROI frames and motion first. If underexposure is confirmed, compare exposure +10% to +20% with gain fixed in a matched scene; check new clipping, motion blur and labeled errors.")):
        if evidence[category]:
            result.append({"title": "Inspect " + category + " armor/light ROIs", "evidence_frames": evidence[category],
                           "action": action, "status": "conditional controlled test; no parameter changed"})
    samples = list(analysis.db.execute("SELECT frame_id,t,blur FROM frames WHERE blur IS NOT NULL ORDER BY blur LIMIT 3"))
    if samples:
        result.append({"title": "Inspect sharpness variation", "evidence_frames": [{"frame_id": r[0], "time_s": r[1], "value": r[2]} for r in samples],
                       "action": "Compare linked frame edge structure and motion. A single Laplacian variance does not distinguish defocus, motion, noise or scene content.",
                       "status": "inspection only; no parameter changed"})
    if not result:
        result.append({"title": "No image-quality evidence available", "status": "collect synchronized images before proposing exposure/gain changes"})
    return result


def render_report(analysis, summary, output):
    rows = analysis.frame_samples()
    charts = "".join(plot_svg(rows, index, label) for index, label in ((2, "Retained-box objectness median per frame"), (3, "Post-NMS candidate count"), (4, "Retained armor count"), (5, "Full-frame mean brightness"), (6, "Full-frame bright fraction"), (7, "Full-frame Laplacian variance"), (8, "Detection latency (ms)"), (9, "Inference latency (ms)"), (10, "Image age at processing (ms)"), (11, "Armor ROI bright fraction (mean over retained detections)")))
    links = []
    for row in rows:
        fid, t = row[:2]
        mapping = analysis.db.execute("SELECT segment,video_frame FROM video WHERE frame_id=? LIMIT 1", (fid,)).fetchone()
        if mapping:
            source = (analysis.root / mapping[0]).resolve()
            path = os.path.relpath(source, output).replace(os.sep, "/")
            video = f'<a href="{html.escape(path, quote=True)}">{html.escape(mapping[0])}</a>, video frame {mapping[1]}'
        else:
            video = "video mapping unavailable"
        links.append(f'<tr id="frame-{fid}"><td>{fid}</td><td>{t:.6f}</td><td>{video}</td><td>{html.escape(str(row[2:]))}</td></tr>')
    escaped = html.escape(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False))
    body = f'''<!doctype html><html lang="en"><meta charset="utf-8"><title>Recognition run {html.escape(str(summary.get("run_id")))}</title>
<style>body{{font:15px system-ui;max-width:1100px;margin:28px auto;padding:0 15px;color:#182b36}}svg{{width:100%;background:#f4f7f9}}circle{{fill:#0075b8}}table{{border-collapse:collapse;width:100%}}td,th{{border:1px solid #ccd5db;padding:5px}}tr:target{{background:#fff1bb}}pre{{overflow:auto;background:#f4f7f9;padding:16px}}h3{{margin-bottom:5px}}</style>
<h1>Vision run</h1><p>Run ID: {html.escape(str(summary.get("run_id")))}. Pipeline: {html.escape(str(summary.get("scope")))}. All charts link to recorded frame IDs below. At most 1000 chart samples; full observations remain in frames.jsonl.</p>
<p>Objectness is not independent corner confidence. Empty-frame ratios are not detection accuracy. Existing tracker/communication snapshots, when present, are recorded observations and do not verify physical control execution.</p>
{charts}<h2>Frame/video lookup</h2><p>Video frame index is authoritative; AVI playback time assumes nominal encoder FPS and is not the camera timeline.</p><table><tr><th>Log frame</th><th>Relative time (s)</th><th>Video mapping</th><th>Score/counts/brightness/clarity</th></tr>{''.join(links)}</table>
<h2>Summary, evidence and limitations</h2><pre>{escaped}</pre></html>'''
    (output / "report.html").write_text(body, encoding="utf-8")


def verify_video(analysis, output, overlay=False):
    try:
        import cv2
    except ImportError as error:
        raise RuntimeError("--verify-video/--overlay require the existing OpenCV Python bindings") from error
    results = []
    for segment, in analysis.db.execute("SELECT DISTINCT segment FROM video ORDER BY segment"):
        capture = cv2.VideoCapture(str(analysis.root / segment))
        if not capture.isOpened():
            results.append({"segment": segment, "error": "decoder_open_failed", "pass": False})
            continue
        writer = None
        count = missing_logs = 0
        fps = capture.get(cv2.CAP_PROP_FPS)
        indexed, minimum, maximum = analysis.db.execute("SELECT COUNT(*),MIN(video_frame),MAX(video_frame) FROM video WHERE segment=?", (segment,)).fetchone()
        try:
            while True:
                ok, image = capture.read()
                if not ok:
                    break
                entry = analysis.db.execute("SELECT video.frame_id,frames.detail FROM video LEFT JOIN frames USING(frame_id) WHERE segment=? AND video_frame=?", (segment, count)).fetchone()
                if entry is None or entry[1] is None:
                    missing_logs += 1
                if overlay:
                    if writer is None:
                        target = output / ("overlay_" + Path(segment).name)
                        writer = cv2.VideoWriter(str(target), cv2.VideoWriter_fourcc(*"MJPG"), fps if number(fps) and fps > 0 else 30, (image.shape[1], image.shape[0]))
                        if not writer.isOpened():
                            raise RuntimeError("overlay encoder could not open " + str(target))
                    if entry and entry[1]:
                        frame = json.loads(entry[1])
                        cv2.putText(image, f'frame {entry[0]} t={frame["time_s"]:.4f}s', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 255), 1)
                        for detection in frame.get("detections") or []:
                            for point in detection.get("corners_xy") or []:
                                if len(point) == 2 and all(number(p) for p in point):
                                    cv2.circle(image, tuple(round(p) for p in point), 3, (0, 255, 0), 1)
                            box = detection.get("bbox_xywh")
                            if box and len(box) == 4 and all(number(v) for v in box):
                                x, y, w, h = (round(v) for v in box)
                                cv2.rectangle(image, (x, y), (x + w, y + h), (255, 255, 0), 1)
                                cv2.putText(image, str(detection.get("name")) + " " + str(detection.get("yolo_score")), (x, max(y - 3, 10)), cv2.FONT_HERSHEY_SIMPLEX, .4, (255, 255, 0), 1)
                    else:
                        cv2.putText(image, "NO MATCHING FRAME LOG", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 1)
                    writer.write(image)
                count += 1
        finally:
            capture.release()
            if writer is not None:
                writer.release()
        results.append({"segment": segment, "decoded_frames": count, "indexed_frames": indexed,
                        "decoded_without_log": missing_logs, "pass": count == indexed and minimum == 0 and maximum == count - 1 and missing_logs == 0})
    return {"decode_verified": bool(results) and all(r["pass"] for r in results), "segments": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--window", type=float, default=10)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--verify-video", action="store_true")
    parser.add_argument("--overlay", action="store_true")
    args = parser.parse_args()
    output = (args.output or args.run_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    analysis = Analysis(args.run_dir, args.window)
    try:
        summary = analysis.summary()
        summary["recommendations"] = recommendations(analysis)
        if args.baseline:
            base = Analysis(args.baseline, args.window)
            try:
                summary["baseline_comparison"] = compare(base.summary(), summary, base.run, analysis.run)
            finally:
                base.close()
        if args.verify_video or args.overlay:
            summary["video_decode_check"] = verify_video(analysis, output, args.overlay)
            summary["video_alignment"]["decode_verified"] = summary["video_decode_check"]["decode_verified"]
        (output / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        render_report(analysis, summary, output)
        print(json.dumps({"run_id": summary["run_id"], "logged_frames": summary["overall"]["processed_logged_frames"], "report": str(output / "report.html"), "recovery_problems": len(summary["recovery_problems"])}, ensure_ascii=False))
    finally:
        analysis.close()


if __name__ == "__main__":
    main()
