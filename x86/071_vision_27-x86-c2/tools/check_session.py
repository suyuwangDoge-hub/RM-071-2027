#!/usr/bin/env python3
"""Minimal Windows-independent checker for one mt_auto_aim_debug session.

Usage:
    python3 tools/check_session.py records/2026-11-07_001
    python3 tools/check_session.py records/2026-11-07_001 --decode --json

Only Python's standard library is required.  cv2 is used when available to
decode the AVI and compare its actual frame count with the CSV index.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path

SCHEMA_VERSION = 1


def load_json(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def load_csv(path: Path) -> tuple[list[dict], list[str]]:
    errors: list[str] = []
    rows: list[dict] = []
    try:
        with path.open(newline="", encoding="utf-8") as stream:
            reader = csv.DictReader(stream)
            if not reader.fieldnames or "frame_id" not in reader.fieldnames:
                return [], [f"{path.name}: missing frame_id header"]
            for line_number, raw in enumerate(reader, start=2):
                row = dict(raw)
                try:
                    row["frame_id"] = int(raw["frame_id"])
                    row["capture_timestamp_ns"] = int(raw["capture_timestamp_ns"])
                    row["process_timestamp_ns"] = int(raw["process_timestamp_ns"])
                    row["armor_count"] = int(raw["armor_count"])
                    row["width"] = int(raw["width"])
                    row["height"] = int(raw["height"])
                    row["detect_ok"] = raw["detect_ok"] == "1"
                    row["target_valid"] = raw["target_valid"] == "1"
                    row["process_ms"] = (
                        float(raw["process_ms"]) if raw.get("process_ms") else None
                    )
                    index = raw.get("video_frame_index", "")
                    row["video_frame_index"] = int(index) if index else None
                except (KeyError, TypeError, ValueError) as error:
                    errors.append(f"{path.name}:{line_number}: {error}")
                    continue
                rows.append(row)
    except OSError as error:
        errors.append(str(error))
    return rows, errors


def load_jsonl(path: Path) -> tuple[list[dict], list[str]]:
    errors: list[str] = []
    rows: list[dict] = []
    try:
        with path.open(encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, start=1):
                if not line.strip():
                    continue
                try:
                    value = json.loads(line)
                except ValueError as error:
                    errors.append(f"{path.name}:{line_number}: {error}")
                    continue
                if not isinstance(value, dict):
                    errors.append(f"{path.name}:{line_number}: not an object")
                    continue
                rows.append(value)
    except OSError as error:
        errors.append(str(error))
    return rows, errors


def percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    low = math.floor(position)
    high = math.ceil(position)
    return ordered[low] + (ordered[high] - ordered[low]) * (position - low)


def summarize(values: list[float]) -> dict:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "p99": None,
                "min": None, "max": None}
    return {
        "count": len(values),
        "mean": statistics.fmean(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "min": min(values),
        "max": max(values),
    }


def decode_video_count(path: Path, decode: bool) -> tuple[int | None, str | None]:
    try:
        import cv2  # type: ignore
    except ImportError:
        return None, "python cv2 not installed"
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        return None, "OpenCV cannot open video"
    if not decode:
        count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        capture.release()
        return (count if count >= 0 else None), None
    count = 0
    while True:
        ok, _ = capture.read()
        if not ok:
            break
        count += 1
    capture.release()
    return count, None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("session", type=Path)
    parser.add_argument("--json", action="store_true", help="print the complete JSON report")
    parser.add_argument("--decode", action="store_true", help="decode every AVI frame")
    args = parser.parse_args()

    root = args.session.resolve()
    problems: list[str] = []
    notes: list[str] = []
    if not root.is_dir():
        print(f"not a directory: {root}", file=sys.stderr)
        return 2

    info = load_json(root / "session_info.json")
    if info is None:
        problems.append("session_info.json missing or invalid")
        info = {}
    if info.get("schema_version") != SCHEMA_VERSION:
        problems.append("session_info schema_version is not 1")

    frames, csv_errors = load_csv(root / "frames.csv")
    problems.extend(csv_errors)
    options = (info.get("recording") or {}).get("options") or {}
    if options.get("record_telemetry", True):
        vision, vision_errors = load_jsonl(root / "vision.jsonl")
        problems.extend(vision_errors)
    else:
        vision = []
    if options.get("record_events", True):
        events, event_errors = load_jsonl(root / "events.jsonl")
        problems.extend(event_errors)
    else:
        events = []

    if not (root / "config_snapshot.yaml").is_file():
        problems.append("config_snapshot.yaml missing")
    if not frames:
        problems.append("frames.csv has no data rows")
    if options.get("record_telemetry", True) and not vision:
        problems.append("vision.jsonl is empty while record_telemetry is enabled")

    csv_by_frame: dict[int, dict] = {}
    for row in frames:
        frame_id = row["frame_id"]
        if frame_id in csv_by_frame:
            problems.append(f"duplicate frame_id in frames.csv: {frame_id}")
        csv_by_frame[frame_id] = row

    vision_by_frame: dict[int, dict] = {}
    for row in vision:
        frame_id = row.get("frame_id")
        if not isinstance(frame_id, int):
            problems.append("vision.jsonl row without integer frame_id")
            continue
        if frame_id in vision_by_frame:
            problems.append(f"duplicate frame_id in vision.jsonl: {frame_id}")
        vision_by_frame[frame_id] = row
        if row.get("schema_version") != SCHEMA_VERSION:
            problems.append(f"vision frame {frame_id}: schema_version is not 1")
        record = row.get("record") or {}
        csv_row = csv_by_frame.get(frame_id)
        if csv_row is None:
            problems.append(f"vision frame {frame_id}: no frames.csv row")
            continue
        if record.get("record_status") != csv_row["record_status"]:
            problems.append(f"frame {frame_id}: record_status differs between CSV and JSONL")
        if record.get("video_frame_index") != csv_row["video_frame_index"]:
            problems.append(f"frame {frame_id}: video_frame_index differs between CSV and JSONL")
        timestamps = row.get("timestamps") or {}
        if timestamps.get("capture_timestamp_ns") != csv_row["capture_timestamp_ns"]:
            problems.append(f"frame {frame_id}: capture timestamp differs between CSV and JSONL")
        if timestamps.get("process_timestamp_ns") != csv_row["process_timestamp_ns"]:
            problems.append(f"frame {frame_id}: process timestamp differs between CSV and JSONL")
        for field in ("width", "height"):
            image = row.get("image") or {}
            if image.get(field) != csv_row[field]:
                problems.append(f"frame {frame_id}: image {field} differs between CSV and JSONL")

    if set(csv_by_frame) != set(vision_by_frame) and vision:
        missing = sorted(set(csv_by_frame) - set(vision_by_frame))[:10]
        extra = sorted(set(vision_by_frame) - set(csv_by_frame))[:10]
        problems.append(f"frame sets differ; CSV-only={missing}, JSONL-only={extra}")

    ordered = sorted(frames, key=lambda row: row["frame_id"])
    capture = [row["capture_timestamp_ns"] for row in ordered]
    for previous, current in zip(capture, capture[1:]):
        if current < previous:
            problems.append("capture_timestamp_ns is not monotonic in frame_id order")
            break
    for row in ordered:
        if row["process_timestamp_ns"] < row["capture_timestamp_ns"]:
            problems.append(f"frame {row['frame_id']}: process timestamp precedes capture")
            break
        if row["width"] <= 0 or row["height"] <= 0:
            problems.append(f"frame {row['frame_id']}: invalid image size")
            break
        if row["process_ms"] is not None and not math.isfinite(row["process_ms"]):
            problems.append(f"frame {row['frame_id']}: non-finite process_ms")
            break

    status_counts = Counter(row["record_status"] for row in ordered)
    detection_frames = sum(1 for row in ordered if row["detect_ok"])
    target_frames = sum(1 for row in ordered if row["target_valid"])
    process_values = [row["process_ms"] for row in ordered if row["process_ms"] is not None]
    image_age = [
        (row["process_timestamp_ns"] - row["capture_timestamp_ns"]) / 1e6 for row in ordered
    ]

    video_rows: dict[str, list[tuple[int, int]]] = defaultdict(list)
    for row in ordered:
        index = row["video_frame_index"]
        if index is None:
            continue
        video_file = row.get("video_file") or ""
        if not video_file:
            problems.append(f"frame {row['frame_id']}: video index without video_file")
            continue
        video_rows[video_file].append((index, row["frame_id"]))
    for video_file, entries in video_rows.items():
        indices = [index for index, _ in entries]
        if len(set(indices)) != len(indices):
            problems.append(f"{video_file}: duplicate video_frame_index")
        if sorted(indices) != list(range(min(indices), max(indices) + 1)):
            problems.append(f"{video_file}: video_frame_index is not contiguous")
        if min(indices) != 0:
            problems.append(f"{video_file}: video_frame_index does not start at 0")

    counters = (info.get("recording") or {}).get("counters") or {}
    if counters.get("video_written") is not None:
        csv_video = sum(1 for row in ordered if row["video_frame_index"] is not None)
        if counters["video_written"] != csv_video:
            problems.append(
                f"session_info video_written={counters['video_written']} but CSV has {csv_video}"
            )
    if counters.get("frames_csv_written") is not None and counters["frames_csv_written"] != len(
        frames
    ):
        problems.append(
            f"session_info frames_csv_written={counters['frames_csv_written']} but CSV has {len(frames)}"
        )
    if counters.get("vision_written") is not None and counters["vision_written"] != len(vision):
        problems.append(
            f"session_info vision_written={counters['vision_written']} but JSONL has {len(vision)}"
        )

    video_report = []
    for entry in (info.get("recording") or {}).get("video_files", []):
        name = entry.get("file")
        if not isinstance(name, str):
            continue
        actual, note = decode_video_count(root / name, args.decode)
        expected = len(video_rows.get(name, []))
        if actual is not None and actual != expected:
            problems.append(f"{name}: decoded {actual} frames but CSV maps {expected}")
        if note:
            notes.append(f"{name}: {note}")
        video_report.append(
            {"file": name, "csv_frames": expected, "decoded_frames": actual,
             "bytes": entry.get("bytes")}
        )

    report = {
        "session": str(root),
        "session_id": info.get("session_id"),
        "schema_version": info.get("schema_version"),
        "files": {
            "video_files": video_report,
            "frames_csv_rows": len(frames),
            "vision_rows": len(vision),
            "events": len(events),
            "config_snapshot": (root / "config_snapshot.yaml").is_file(),
        },
        "counts": {
            "processed_frames": len(frames),
            "detection_frames": detection_frames,
            "target_valid_frames": target_frames,
            "detection_success_rate": detection_frames / len(frames) if frames else None,
            "target_valid_rate": target_frames / len(frames) if frames else None,
            "record_status": dict(status_counts),
            "video_frames_mapped": sum(len(entries) for entries in video_rows.values()),
        },
        "timing_ms": {
            "process": summarize(process_values),
            "capture_to_process": summarize(image_age),
        },
        "session_recording": {
            "complete": (info.get("recording") or {}).get("complete"),
            "counters": counters,
            "finish_state": info.get("finish_state"),
        },
        "events": events[:20],
        "notes": notes,
        "problems": problems,
        "ok": not problems,
    }
    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        print(f"session: {root}")
        print(f"schema_version: {report['schema_version']}")
        print(
            f"frames: csv={len(frames)} vision={len(vision)} events={len(events)} "
            f"video_mapped={report['counts']['video_frames_mapped']}"
        )
        rate = report["counts"]["detection_success_rate"]
        target_rate = report["counts"]["target_valid_rate"]
        print(
            f"detection_success: {detection_frames}/{len(frames)}"
            + (f" ({rate:.3%})" if rate is not None else "")
        )
        print(
            f"target_valid: {target_frames}/{len(frames)}"
            + (f" ({target_rate:.3%})" if target_rate is not None else "")
        )
        print(f"record_status: {dict(status_counts)}")
        process_stats = report["timing_ms"]["process"]
        age_stats = report["timing_ms"]["capture_to_process"]
        print(
            "process_ms: "
            f"mean={process_stats['mean']}, p95={process_stats['p95']}, p99={process_stats['p99']}"
        )
        print(
            "capture_to_process_ms: "
            f"mean={age_stats['mean']}, p95={age_stats['p95']}, max={age_stats['max']}"
        )
        for video in video_report:
            print(
                f"video {video['file']}: csv={video['csv_frames']} "
                f"decoded={video['decoded_frames']} bytes={video['bytes']}"
            )
        print(f"recording_complete: {(info.get('recording') or {}).get('complete')}")
        for note in notes:
            print(f"note: {note}")
        if problems:
            print(f"PROBLEMS ({len(problems)}):")
            for problem in problems[:50]:
                print(f"  - {problem}")
            if len(problems) > 50:
                print(f"  ... {len(problems) - 50} more")
        else:
            print("OK: frames, timestamps, video indices and counters are consistent")
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
