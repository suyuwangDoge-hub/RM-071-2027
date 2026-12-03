#!/usr/bin/env python3
"""Build a Workbench-compatible Auto_debug package from a video + detections.csv.

By default it compares three synthetic variants (base, fx+2%, cx+20px).
With --variants-yaml it compares named calibrations from a YAML file, e.g.

  checker:
    camera_matrix: [...9 values...]
    distort_coeffs: [...5 values...]
  twodist:
    camera_matrix: [...]

For each variant it solves PnP per detection, duplicates the detections as one
experiment per calibration, and writes the package layout the Workbench autotune
page expects. No camera is involved.
"""
import argparse
import csv
import json
import os
import shutil
import statistics
from datetime import datetime

import cv2
import numpy as np
import yaml

LIGHTBAR = 0.056
SMALL_W = 0.135
BIG_W = 0.230


def object_points(kind):
    width = BIG_W if kind == "big" else SMALL_W
    return np.array([
        [0, width / 2, LIGHTBAR / 2],
        [0, -width / 2, LIGHTBAR / 2],
        [0, -width / 2, -LIGHTBAR / 2],
        [0, width / 2, -LIGHTBAR / 2],
    ], dtype=np.float64)


def solve_pnp(points, kind, K, D, max_error=5.0):
    obj = object_points(kind).reshape(-1, 1, 3)
    img = np.array(points, dtype=np.float64).reshape(-1, 1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok or tvec[2, 0] <= 0:
        return None
    projected, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    projected = projected.reshape(-1, 2)
    error = float(np.linalg.norm(projected - img.reshape(-1, 2), axis=1).mean())
    return {
        "error": error,
        "valid": error <= max_error,
        "pts": projected,
        "tx": float(tvec[0, 0]), "ty": float(tvec[1, 0]), "tz": float(tvec[2, 0]),
    }


def variant_calibrations(base_path, variants_path=None):
    base = yaml.safe_load(open(base_path, encoding="utf-8"))
    if variants_path:
        spec = yaml.safe_load(open(variants_path, encoding="utf-8"))
        variants = {}
        for name, item in spec.items():
            variants[name] = (
                np.array(item["camera_matrix"], dtype=np.float64).reshape(3, 3),
                np.array(item["distort_coeffs"], dtype=np.float64).reshape(1, 5),
            )
        return variants
    K = np.array(base["camera_matrix"], dtype=np.float64).reshape(3, 3)
    D = np.array(base["distort_coeffs"], dtype=np.float64).reshape(1, 5)
    variants = {"base": (K.copy(), D.copy())}
    fx = K.copy()
    fx[0, 0] *= 1.02
    fx[1, 1] *= 1.02
    variants["fx102"] = (fx, D.copy())
    cx = K.copy()
    cx[0, 2] += 20.0
    variants["cx20"] = (cx, D.copy())
    return variants


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--detections", required=True)
    parser.add_argument("--frames", required=True)
    parser.add_argument("--video", required=True)
    parser.add_argument("--out", required=True, help="package parent directory")
    parser.add_argument("--package-id", default="VideoPnP_20261123")
    parser.add_argument("--capture-id", default="video_capture")
    parser.add_argument("--cal", default="configs/calibration.yaml")
    parser.add_argument("--variants-yaml", default="", help="named calibration variants YAML")
    parser.add_argument("--score", type=float, default=0.2)
    parser.add_argument("--nms", type=float, default=0.3)
    parser.add_argument("--min-confidence", type=float, default=0.8)
    parser.add_argument("--use-traditional", default="false")
    parser.add_argument("--use-roi", default="false")
    parser.add_argument("--reference-header", default="")
    args = parser.parse_args()

    with open(args.detections, encoding="utf-8", newline="") as handle:
        detections = list(csv.DictReader(handle))
    if not detections:
        raise SystemExit("no detections")
    frames = sorted(f for f in os.listdir(args.frames) if f.endswith(".jpg"))
    frame_count = len(frames)

    variants = variant_calibrations(args.cal, args.variants_yaml or None)
    package = os.path.join(args.out, args.package_id)
    if os.path.exists(package):
        shutil.rmtree(package)
    for sub in ("videos", "tables", "results", "annotations"):
        os.makedirs(os.path.join(package, sub), exist_ok=True)
    frame_dir = os.path.join(package, "videos", args.capture_id)
    os.makedirs(frame_dir, exist_ok=True)
    for name in frames:
        shutil.copy2(os.path.join(args.frames, name), os.path.join(frame_dir, name))
    shutil.copy2(args.video, os.path.join(package, "videos", args.capture_id + ".avi"))

    header = None
    if args.reference_header and os.path.exists(args.reference_header):
        with open(args.reference_header, encoding="utf-8", newline="") as handle:
            header = next(csv.reader(handle))
    if not header:
        header = ["experiment_id", "capture_id", "capture_started_at", "video_path",
                  "camera_serial", "exposure_us", "gain_db", "gamma", "white_balance_mode",
                  "width", "height", "actual_fps", "capture_fps", "delivered_fps", "video_fps",
                  "yolo_model", "score_threshold", "nms_threshold", "min_confidence",
                  "use_traditional", "use_roi", "roi", "mean_confidence", "median_confidence",
                  "empty_detection_ratio", "detection_positive", "detection_count", "frame_count",
                  "pnp_attempts", "pnp_valid_count", "pnp_valid_ratio", "pnp_mean_error_px",
                  "objective_score", "rank", "gt_available", "experiment_status", "failure_reason"]

    experiments = []
    detection_rows = []
    for label, (K, D) in variants.items():
        experiment_id = f"{args.capture_id}_{label}"
        errors = []
        valid = 0
        for det in detections:
            points = [(float(det[f"x{i}"]), float(det[f"y{i}"])) for i in range(1, 5)]
            result = solve_pnp(points, det.get("type", "small"), K, D)
            row = {
                "experiment_id": experiment_id,
                "capture_id": args.capture_id,
                "frame_id": det["frame_id"],
                "detection_id": det["detection_id"],
                "confidence": det["confidence"],
                "name": det["name"],
                "color": det["color"],
                "type": det["type"],
                "bbox_x": det["bbox_x"], "bbox_y": det["bbox_y"],
                "bbox_w": det["bbox_w"], "bbox_h": det["bbox_h"],
                "pnp_valid": "false",
            }
            for i in range(1, 5):
                row[f"x{i}"] = det[f"x{i}"]
                row[f"y{i}"] = det[f"y{i}"]
            if result:
                errors.append(result["error"])
                valid += int(result["valid"])
                row["pnp_valid"] = "true" if result["valid"] else "false"
                row["pnp_error_px"] = f"{result['error']:.4f}"
                row["pnp_tx"] = f"{result['tx']:.6f}"
                row["pnp_ty"] = f"{result['ty']:.6f}"
                row["pnp_tz"] = f"{result['tz']:.6f}"
                for i in range(4):
                    row[f"pnp_x{i+1}"] = f"{result['pts'][i][0]:.6f}"
                    row[f"pnp_y{i+1}"] = f"{result['pts'][i][1]:.6f}"
            detection_rows.append(row)
        confs = [float(d["confidence"]) for d in detections]
        experiments.append({
            "experiment_id": experiment_id,
            "capture_id": args.capture_id,
            "capture_started_at": datetime.now().strftime("%Y-%m-%dT%H:%M:%S"),
            "video_path": f"videos/{args.capture_id}.avi",
            "camera_serial": "video",
            "exposure_us": 0, "gain_db": 0, "gamma": 1, "white_balance_mode": 0,
            "width": 1440, "height": 1080,
            "actual_fps": 30, "capture_fps": 30, "delivered_fps": 30, "video_fps": 30,
            "yolo_model": "assets/yolov5.xml",
            "score_threshold": args.score, "nms_threshold": args.nms,
            "min_confidence": args.min_confidence,
            "use_traditional": args.use_traditional, "use_roi": args.use_roi, "roi": "full",
            "mean_confidence": f"{statistics.mean(confs):.6f}",
            "median_confidence": f"{statistics.median(confs):.6f}",
            "empty_detection_ratio": 0,
            "detection_positive": "true",
            "detection_count": len(detections), "frame_count": frame_count,
            "pnp_attempts": len(detections),
            "pnp_valid_count": valid,
            "pnp_valid_ratio": f"{(valid / len(detections)):.6f}" if detections else "",
            "pnp_mean_error_px": f"{(sum(errors) / len(errors)):.4f}" if errors else "",
            "objective_score": 1.0,
            "gt_available": "false",
            "experiment_status": "SUCCESS",
            "failure_reason": "",
        })

    experiments.sort(key=lambda e: float(e["pnp_mean_error_px"] or 1e9))
    for rank, exp in enumerate(experiments, 1):
        exp["rank"] = rank

    # detections.csv
    det_header = ["experiment_id", "capture_id", "frame_id", "detection_id", "confidence",
                  "name", "color", "type", "bbox_x", "bbox_y", "bbox_w", "bbox_h",
                  "x1", "y1", "x2", "y2", "x3", "y3", "x4", "y4",
                  "pnp_valid", "pnp_x1", "pnp_y1", "pnp_x2", "pnp_y2", "pnp_x3", "pnp_y3",
                  "pnp_x4", "pnp_y4", "pnp_error_px", "pnp_tx", "pnp_ty", "pnp_tz"]
    with open(os.path.join(package, "tables", "detections.csv"), "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=det_header, lineterminator="\n", extrasaction="ignore")
        writer.writeheader()
        writer.writerows(detection_rows)

    # all_experiments.csv
    with open(os.path.join(package, "tables", "all_experiments.csv"), "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=header, lineterminator="\n", extrasaction="ignore")
        writer.writeheader()
        for exp in experiments:
            writer.writerow({key: exp.get(key, "") for key in header})

    # other tables (minimal)
    with open(os.path.join(package, "tables", "capture_parameters.csv"), "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["capture_id", "video_path", "frames", "width", "height"])
        writer.writerow([args.capture_id, f"videos/{args.capture_id}.avi", frame_count, 1440, 1080])
    with open(os.path.join(package, "tables", "recognition_parameters.csv"), "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["recognition_id", "score_threshold", "nms_threshold", "min_confidence",
                         "use_traditional", "use_roi"])
        for exp in experiments:
            writer.writerow([exp["experiment_id"], args.score, args.nms, args.min_confidence,
                             args.use_traditional, args.use_roi])
    for name, header_row in [
        ("image_stats.csv", ["capture_id", "frame_id", "time_s", "mean_brightness"]),
        ("frame_metrics.csv", ["experiment_id", "capture_id", "frame_id", "detections", "mean_confidence"]),
        ("roi_metrics.csv", ["experiment_id", "capture_id", "frame_id", "detection_id"]),
    ]:
        with open(os.path.join(package, "tables", name), "w", encoding="utf-8", newline="") as handle:
            csv.writer(handle, lineterminator="\n").writerow(header_row)

    # json metadata
    manifest = {
        "schema": "auto_debug_package", "version": 1, "package_id": args.package_id,
        "created_at": datetime.now().strftime("%Y-%m-%dT%H:%M:%S"),
        "camera_connected": False,
        "camera": {"model": "video", "serial": "video", "width": 1440, "height": 1080},
        "counts": {"captures_requested": 1, "captures_done": 1,
                   "experiments_total": len(experiments), "experiments_success": len(experiments)},
        "gt_available": False, "experiment_status": "SUCCESS",
        "model": {"name": "yolov5", "path": "assets/yolov5.xml"},
        "source": {"video": os.path.basename(args.video), "note": "video-only offline PnP package"},
    }
    json.dump(manifest, open(os.path.join(package, "manifest.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    json.dump({"schema": "auto_debug_camera_info", "model": "video", "serial": "video",
               "width": 1440, "height": 1080},
              open(os.path.join(package, "camera_info.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    json.dump({args.capture_id: {"capture_id": args.capture_id,
                                 "video_path": f"videos/{args.capture_id}.avi",
                                 "frame_dir": f"videos/{args.capture_id}",
                                 "frames": frame_count, "width": 1440, "height": 1080,
                                 "actual_fps": 30}},
              open(os.path.join(package, "captures.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    json.dump({exp["experiment_id"]: exp for exp in experiments},
              open(os.path.join(package, "experiments.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    json.dump({"requested_exposure_us": [], "requested_gain_db": [],
               "executed_exposure_us": [], "executed_gain_db": [], "search_mode": "video"},
              open(os.path.join(package, "parameter_space.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    json.dump({"experiments_total": len(experiments), "experiments_success": len(experiments),
               "experiments_failed": 0, "captures_requested": 1, "captures_done": 1,
               "gt_available": False, "detection_positive_experiments": len(experiments),
               "objective_definition": "video-only package; PnP comparison across calibrations"},
              open(os.path.join(package, "results", "metrics.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    json.dump([{"rank": exp["rank"], "experiment_id": exp["experiment_id"],
                "capture_id": exp["capture_id"], "objective_score": exp["objective_score"],
                "mean_confidence": exp["mean_confidence"], "empty_detection_ratio": 0}
               for exp in experiments],
              open(os.path.join(package, "results", "ranking.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    best = experiments[0]
    json.dump({"experiment_id": best["experiment_id"], "capture_id": best["capture_id"],
               "objective_score": best["objective_score"],
               "camera": {"exposure_us": 0, "gain_db": 0},
               "yolo": {"score_threshold": args.score, "nms_threshold": args.nms,
                        "min_confidence": args.min_confidence,
                        "use_traditional": args.use_traditional == "true",
                        "use_roi": args.use_roi == "true"},
               "gt_available": False,
               "ranking_basis": "PnP mean error across calibration variants (video-only)"},
              open(os.path.join(package, "results", "best_parameters.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    json.dump({"gt_available": False, "reason": "video-only package has no GT", "boxes": []},
              open(os.path.join(package, "annotations", "ground_truth.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    pnp_info = {"enabled": True, "method": "video-only offline: cv2.solvePnP(SOLVEPNP_IPPE)",
                "frame": "camera", "max_error_px": 5.0, "armor_model": {
                    "lightbar_length_m": LIGHTBAR, "small_armor_width_m": SMALL_W,
                    "big_armor_width_m": BIG_W},
                "calibrations": {label: {"camera_matrix": K.reshape(-1).tolist(),
                                         "distort_coeffs": D.reshape(-1).tolist()}
                                 for label, (K, D) in variants.items()}}
    json.dump(pnp_info, open(os.path.join(package, "pnp_info.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    archive = os.path.join(args.out, args.package_id)
    shutil.make_archive(archive, "zip", args.out, args.package_id)
    print("package:", package)
    print("zip:", archive + ".zip")
    print("experiments:", len(experiments), "detections:", len(detection_rows), "frames:", frame_count)
    for exp in experiments:
        print(exp["experiment_id"], "pnp_mean", exp["pnp_mean_error_px"], "rank", exp["rank"])


if __name__ == "__main__":
    main()
