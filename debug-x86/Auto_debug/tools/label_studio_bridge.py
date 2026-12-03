#!/usr/bin/env python3
"""Label Studio <-> Auto_debug package bridge (stdlib only).

Export:  python3 tools/label_studio_bridge.py export --package auto_runs/... --capture capture_33
Import:  python3 tools/label_studio_bridge.py import --package auto_runs/... --labels export.json

Label Studio uses a 4-point Polygon named "armor".  Export writes predictions from the
best experiment for the chosen capture; import accepts Label Studio's JSON export,
writes annotations/ground_truth.json, and recomputes precision/recall/F1/corner_error
in tables/all_experiments.csv.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


def read_json(path: Path, default):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return default


def load_csv(path: Path):
    if not path.exists():
        return [], []
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    return (list(rows[0].keys()) if rows else []), rows


def write_csv(path: Path, header, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=header, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in header})


def fnum(value, default=0.0):
    try:
        return float(value)
    except Exception:
        return default


def polygon_percent(points, width, height):
    return [[p[0] / width * 100.0, p[1] / height * 100.0] for p in points]


def ls_points_to_pixels(points, width, height):
    out = []
    for p in points:
        x, y = float(p[0]), float(p[1])
        if x <= 1.5:
            x *= 100.0
        if y <= 1.5:
            y *= 100.0
        out.append([x / 100.0 * width, y / 100.0 * height])
    return out


def bbox(points):
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return [min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys)]


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[0] + a[2], b[0] + b[2]), min(a[1] + a[3], b[1] + b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = a[2] * a[3] + b[2] * b[3] - inter
    return inter / union if union > 0 else 0.0


def command_export(args):
    package = Path(args.package)
    captures = read_json(package / "captures.json", {})
    _, experiments = load_csv(package / "tables" / "all_experiments.csv")
    best = read_json(package / "results" / "best_parameters.json", {})
    capture_id = args.capture or next(iter(captures), None)
    if not capture_id or capture_id not in captures:
        raise SystemExit("capture not found")
    cap = captures[capture_id]
    width, height = fnum(cap.get("width"), 1440), fnum(cap.get("height"), 1080)
    frames = int(fnum(cap.get("frames"), 0))
    candidates = [r for r in experiments if r.get("capture_id") == capture_id]
    chosen = next((r for r in candidates if r.get("experiment_id") == best.get("experiment_id")), None)
    chosen = chosen or (candidates[0] if candidates else None)
    preds = {}
    if chosen:
        _, detections = load_csv(package / "tables" / "detections" / f"{chosen['experiment_id']}.csv")
        for row in detections:
            frame = int(fnum(row.get("frame_id"), -1))
            pts = []
            for i in range(1, 5):
                if row.get(f"x{i}") is not None and row.get(f"y{i}") is not None:
                    pts.append([fnum(row[f"x{i}"]), fnum(row[f"y{i}"])])
            if len(pts) == 4:
                preds.setdefault(frame, []).append(pts)
    tasks = []
    for frame in range(frames):
        image = (package / "videos" / capture_id / f"frame_{frame:04d}.jpg").resolve()
        result = []
        for pts in preds.get(frame, []):
            result.append({
                "original_width": width, "original_height": height,
                "from_name": "armor", "to_name": "image", "type": "polygon",
                "value": {"points": polygon_percent(pts, width, height), "polygonlabels": ["armor"]},
            })
        tasks.append({
            "data": {"image": str(image), "package_id": package.name,
                     "capture_id": capture_id, "frame_id": frame},
            "predictions": [{"model_version": "auto_debug", "result": result}] if result else [],
        })
    out = Path(args.output) if args.output else package / "annotations" / "label_studio_tasks.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(tasks, ensure_ascii=False, indent=2), encoding="utf-8")
    (out.parent / "label_studio_config.xml").write_text(
        '<View><Image name="image" value="$image"/>'
        '<Polygon name="armor" toName="image" strokeWidth="3" pointSize="small">'
        '<Labels name="labels" toName="armor"><Label value="armor" background="#ffd629"/></Labels>'
        "</Polygon></View>\n", encoding="utf-8")
    print(f"exported {len(tasks)} tasks -> {out}")


def command_import(args):
    package = Path(args.package)
    captures = read_json(package / "captures.json", {})
    data = read_json(Path(args.labels), [])
    tasks = data if isinstance(data, list) else data.get("tasks", [])
    frames = []
    for task in tasks:
        d = task.get("data") or {}
        capture_id = str(d.get("capture_id", ""))
        frame_id = int(fnum(d.get("frame_id"), -1))
        if capture_id not in captures or frame_id < 0:
            continue
        cap = captures[capture_id]
        width = fnum(cap.get("width"), 1440)
        height = fnum(cap.get("height"), 1080)
        annotations = task.get("annotations") or []
        annotation = next((a for a in annotations if not a.get("was_cancelled")), None)
        armors = []
        if annotation:
            for result in annotation.get("result", []):
                value = result.get("value") or {}
                w = fnum(result.get("original_width"), width)
                h = fnum(result.get("original_height"), height)
                if value.get("points"):
                    pts = ls_points_to_pixels(value["points"], w, h)
                elif value.get("x") is not None:
                    x, y = fnum(value.get("x")), fnum(value.get("y"))
                    rw, rh = fnum(value.get("width")), fnum(value.get("height"))
                    pts = ls_points_to_pixels([[x, y], [x + rw, y], [x + rw, y + rh], [x, y + rh]], w, h)
                else:
                    continue
                if len(pts) < 3:
                    continue
                armors.append({"name": "armor", "color": "", "type": "",
                               "points": pts, "bbox": bbox(pts)})
        frames.append({"capture_id": capture_id, "frame_id": frame_id, "armors": armors})
    gt = {"schema": "aaw_gt_v1", "package_id": package.name, "gt_available": True, "frames": frames}
    out = package / "annotations" / "ground_truth.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(gt, ensure_ascii=False, indent=2), encoding="utf-8")

    header, rows = load_csv(package / "tables" / "all_experiments.csv")
    for key in ["tp", "fp", "fn", "precision", "recall", "f1", "corner_error", "gt_available"]:
        if key not in header:
            header.append(key)
    gt_by_capture = {}
    for item in frames:
        gt_by_capture.setdefault(item["capture_id"], {})[int(item["frame_id"])] = item["armors"]
    for row in rows:
        cap_id = row.get("capture_id", "")
        gt_frames = gt_by_capture.get(cap_id)
        if not gt_frames:
            row["gt_available"] = "false"
            continue
        _, detections = load_csv(package / "tables" / "detections" / f"{row['experiment_id']}.csv")
        preds = {}
        for d in detections:
            frame = int(fnum(d.get("frame_id"), -1))
            pts = [[fnum(d.get(f"x{i}")), fnum(d.get(f"y{i}"))] for i in range(1, 5)]
            preds.setdefault(frame, []).append((fnum(d.get("bbox_x")), fnum(d.get("bbox_y")),
                                                fnum(d.get("bbox_w")), fnum(d.get("bbox_h")), pts))
        tp = fp = fn = 0
        corner, corner_n = 0.0, 0
        for frame_id, armors in gt_frames.items():
            ps = preds.get(frame_id, [])
            used = [False] * len(ps)
            for armor in armors:
                gb = tuple(armor["bbox"])
                best = max(((iou(gb, tuple(p[:4])), i) for i, p in enumerate(ps) if not used[i]),
                           default=(-1.0, -1), key=lambda x: x[0])
                if best[0] >= 0.5:
                    used[best[1]] = True
                    tp += 1
                    gpts = armor.get("points", [])
                    ppts = ps[best[1]][4]
                    if len(gpts) == 4 and len(ppts) == 4:
                        diag = math.hypot(gb[2], gb[3]) or 1.0
                        for a, b in zip(gpts, ppts):
                            corner += math.dist(a, b) / diag
                            corner_n += 1
                else:
                    fn += 1
            fp += sum(1 for used_flag in used if not used_flag)
        precision = tp / (tp + fp) if tp + fp else 0.0
        recall = tp / (tp + fn) if tp + fn else 0.0
        f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
        row.update({"tp": tp, "fp": fp, "fn": fn, "precision": precision, "recall": recall,
                    "f1": f1, "corner_error": corner / corner_n if corner_n else "",
                    "gt_available": "true"})
    write_csv(package / "tables" / "all_experiments.csv", header, rows)
    manifest_path = package / "manifest.json"
    manifest = read_json(manifest_path, {})
    if isinstance(manifest, dict):
        manifest["gt_available"] = True
        manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"imported {len(frames)} GT frames; updated {len(rows)} experiments")


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    e = sub.add_parser("export")
    e.add_argument("--package", required=True)
    e.add_argument("--capture")
    e.add_argument("--output")
    e.set_defaults(func=command_export)
    i = sub.add_parser("import")
    i.add_argument("--package", required=True)
    i.add_argument("--labels", required=True)
    i.set_defaults(func=command_import)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
