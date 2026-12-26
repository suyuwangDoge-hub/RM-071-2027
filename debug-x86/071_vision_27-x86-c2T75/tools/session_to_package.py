#!/usr/bin/env python3
"""Convert one mt_auto_aim_debug session (records/<id>) into an Auto_debug
Workbench package (AutoTuning_<id>.zip).

Reads vision.jsonl detections + timing, config_snapshot.yaml params, runs PnP
per detection, and writes the package layout the AutoAimWorkbench imports.

Usage:
  python3 tools/session_to_package.py --session records/2026-11-24_001 \
      [--cal configs/calibration.yaml] [--out auto_runs] [--max-frames 2000]
"""
import argparse
import csv
import json
import os
import shutil
import statistics
import sys
from datetime import datetime

import cv2
import numpy as np
import yaml

LIGHTBAR = 0.056
SMALL_W = 0.135
BIG_W = 0.230

DET_HEADER = [
    "experiment_id", "capture_id", "frame_id", "detection_id", "confidence",
    "name", "color", "type", "bbox_x", "bbox_y", "bbox_w", "bbox_h",
    "x1", "y1", "x2", "y2", "x3", "y3", "x4", "y4",
    "pnp_valid", "pnp_x1", "pnp_y1", "pnp_x2", "pnp_y2", "pnp_x3", "pnp_y3",
    "pnp_x4", "pnp_y4", "pnp_error_px", "pnp_tx", "pnp_ty", "pnp_tz",
]

EXP_HEADER = [
    "experiment_id", "capture_id", "capture_started_at", "video_path",
    "camera_serial", "exposure_us", "gain_db", "gamma", "white_balance_mode",
    "width", "height", "actual_fps", "capture_fps", "delivered_fps", "video_fps",
    "yolo_model", "score_threshold", "nms_threshold", "min_confidence",
    "use_traditional", "use_roi", "roi", "mean_confidence", "median_confidence",
    "empty_detection_ratio", "detection_positive", "detection_count", "frame_count",
    "pnp_attempts", "pnp_valid_count", "pnp_valid_ratio", "pnp_mean_error_px",
    "objective_score", "rank", "gt_available", "experiment_status", "failure_reason",
]


def object_points(kind):
    w = BIG_W if kind == "big" else SMALL_W
    return np.array([
        [0, w / 2, LIGHTBAR / 2],
        [0, -w / 2, LIGHTBAR / 2],
        [0, -w / 2, -LIGHTBAR / 2],
        [0, w / 2, -LIGHTBAR / 2],
    ], dtype=np.float64)


def solve_pnp(corners, kind, K, D, max_error=5.0):
    obj = object_points(kind).reshape(-1, 1, 3)
    img = np.array(corners, dtype=np.float64).reshape(-1, 1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok or tvec[2, 0] <= 0:
        return None
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    proj = proj.reshape(-1, 2)
    err = float(np.linalg.norm(proj - img.reshape(-1, 2), axis=1).mean())
    return {"error": err, "valid": err <= max_error, "pts": proj,
            "tx": float(tvec[0, 0]), "ty": float(tvec[1, 0]), "tz": float(tvec[2, 0])}


def mat33(v):
    return np.array([float(x) for x in v], dtype=np.float64).reshape(3, 3)


def load_yaml(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--session", required=True)
    ap.add_argument("--cal", default="")
    ap.add_argument("--out", default="auto_runs")
    ap.add_argument("--max-frames", type=int, default=2000)
    args = ap.parse_args()

    sess = args.session.rstrip("/")
    if not os.path.isdir(sess):
        raise SystemExit("no such session: " + sess)
    sid = os.path.basename(sess)

    cfg_path = os.path.join(sess, "config_snapshot.yaml")
    cfg = load_yaml(cfg_path) if os.path.exists(cfg_path) else {}
    info_path = os.path.join(sess, "session_info.json")
    info = load_json(info_path) if os.path.exists(info_path) else {}

    # intrinsics: prefer --cal, else the session's own snapshot
    if args.cal and os.path.exists(args.cal):
        cal = load_yaml(args.cal)
        K = mat33(cal["camera_matrix"])
        D = np.array(cal.get("distort_coeffs", [0] * 5), dtype=np.float64).reshape(1, 5)
    elif cfg.get("camera_matrix"):
        K = mat33(cfg["camera_matrix"])
        D = np.array(cfg.get("distort_coeffs", [0] * 5), dtype=np.float64).reshape(1, 5)
    else:
        K = np.eye(3)
        D = np.zeros((1, 5))

    exposure_us = float(cfg.get("exposure_ms", 0)) * 1000.0
    gain_db = float(cfg.get("gain", 0))
    min_conf = float(cfg.get("min_confidence", 0.8))
    use_trad = bool(cfg.get("use_traditional", False))
    use_roi = bool(cfg.get("use_roi", False))
    score_thr = float(cfg.get("score_threshold", 0.7 if cfg.get("yolo_name") == "yolov5" else 0.2))
    nms_thr = float(cfg.get("nms_threshold", 0.3))
    yolo_model = cfg.get("yolov5_model_path") or cfg.get("yolo_name", "yolov5")

    capture_id = "live_" + sid
    package_id = "AutoTuning_" + sid
    pkg = os.path.join(args.out, package_id)
    # 同一天、不同 Session 根目录可能使用同一编号。重导出时保留原包。
    number = 1
    while os.path.exists(pkg) or os.path.exists(pkg + ".zip"):
        number += 1
        package_id = "AutoTuning_%s_%02d" % (sid, number)
        pkg = os.path.join(args.out, package_id)
    os.makedirs(pkg)
    for sub in ("videos", "tables", "results", "annotations"):
        os.makedirs(os.path.join(pkg, sub), exist_ok=True)
    frame_dir = os.path.join(pkg, "videos", capture_id)
    os.makedirs(frame_dir, exist_ok=True)

    video_src = os.path.join(sess, "raw_camera.avi")
    has_video = os.path.exists(video_src) and os.path.getsize(video_src) > 0
    options = (info.get("recording") or {}).get("options") or cfg.get("session_recording") or {}
    video_fps = float(options.get("video_fps", cfg.get("video_fps", cfg.get("record_fps", 30))))
    width, height = cfg.get("width", 1440), cfg.get("height", 1080)
    if options.get("record_raw_video") and not has_video:
        raise SystemExit("record_raw_video enabled but raw_camera.avi is missing or empty")
    if has_video:
        cap = cv2.VideoCapture(video_src)
        try:
            if not cap.isOpened():
                raise SystemExit("cannot read " + video_src)
            if cap.get(cv2.CAP_PROP_FPS) > 0:
                video_fps = cap.get(cv2.CAP_PROP_FPS)
            width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        finally:
            cap.release()
        shutil.copy2(video_src, os.path.join(pkg, "videos", capture_id + ".avi"))

    # 保留原始帧号、时间戳、通信记录以及本次生效的 YAML，AVI 在 videos 下仅存一份。
    session_dir = os.path.join(pkg, "session")
    os.makedirs(session_dir)
    for name in ("config_snapshot.yaml", "session_info.json", "frames.csv", "vision.jsonl", "events.jsonl"):
        src = os.path.join(sess, name)
        if os.path.isfile(src):
            shutil.copy2(src, session_dir)

    det_rows, frame_rows = [], []
    loop_list, age_list, confs = [], [], []
    n_frames = 0
    vpath = os.path.join(sess, "vision.jsonl")
    if os.path.exists(vpath):
        with open(vpath, encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    d = json.loads(line)
                except Exception:
                    continue
                if not isinstance(d, dict):
                    continue
                # C2 可以跳过采集帧。工作台按 AVI 的从零开始的帧序号查找图像。
                record = d.get("record") or {}
                fid = d.get("frame_id", n_frames)
                if has_video and "video_frame_index" in record:
                    fid = record["video_frame_index"]
                    if fid is None:
                        continue  # 缺视频的记录仍完整保存在 session/ 下
                    if record.get("video_file") not in (None, "raw_camera.avi"):
                        raise SystemExit("workbench export requires a single AVI (max_segment_frames: 0)")
                n_frames += 1
                t = d.get("timings_ms") or {}
                loop, age = t.get("loop"), t.get("image_age")
                if isinstance(loop, (int, float)):
                    loop_list.append(float(loop))
                if isinstance(age, (int, float)):
                    age_list.append(float(age))
                dets = d.get("detections") or []
                frame_conf = []
                for det in dets:
                    corners = det.get("corners_xy") or []
                    if len(corners) < 4:
                        continue
                    xs = [float(p[0]) for p in corners[:4]]
                    ys = [float(p[1]) for p in corners[:4]]
                    conf = float(det.get("yolo_score", 0) or 0)
                    name = det.get("name", "")
                    color = det.get("color", "")
                    typ = det.get("type", "small")
                    bbox = det.get("bbox_xywh") or [0, 0, 0, 0]
                    res = solve_pnp(list(zip(xs, ys)), typ, K, D)
                    row = {
                        "experiment_id": capture_id, "capture_id": capture_id,
                        "frame_id": fid, "detection_id": det.get("detection_id", len(det_rows)),
                        "confidence": "%.6f" % conf, "name": name, "color": color, "type": typ,
                        "bbox_x": "%.2f" % bbox[0], "bbox_y": "%.2f" % bbox[1],
                        "bbox_w": "%.2f" % bbox[2], "bbox_h": "%.2f" % bbox[3],
                        "x1": "%.6f" % xs[0], "y1": "%.6f" % ys[0],
                        "x2": "%.6f" % xs[1], "y2": "%.6f" % ys[1],
                        "x3": "%.6f" % xs[2], "y3": "%.6f" % ys[2],
                        "x4": "%.6f" % xs[3], "y4": "%.6f" % ys[3],
                        "pnp_valid": "false",
                    }
                    if res:
                        row["pnp_valid"] = "true" if res["valid"] else "false"
                        row["pnp_error_px"] = "%.4f" % res["error"]
                        row["pnp_tx"] = "%.6f" % res["tx"]
                        row["pnp_ty"] = "%.6f" % res["ty"]
                        row["pnp_tz"] = "%.6f" % res["tz"]
                        for i in range(4):
                            row["pnp_x%d" % (i + 1)] = "%.6f" % res["pts"][i][0]
                            row["pnp_y%d" % (i + 1)] = "%.6f" % res["pts"][i][1]
                    det_rows.append(row)
                    confs.append(conf)
                    frame_conf.append(conf)
                frame_rows.append({
                    "experiment_id": capture_id, "capture_id": capture_id, "frame_id": fid,
                    "detections": len(dets),
                    "mean_confidence": "%.6f" % statistics.mean(frame_conf) if frame_conf else "",
                    "loop_ms": "%.3f" % loop if isinstance(loop, (int, float)) else "",
                    "image_age_ms": "%.3f" % age if isinstance(age, (int, float)) else "",
                })

    # extract a bounded number of frames for the workbench frame dir
    if has_video and n_frames <= args.max_frames:
        cap = cv2.VideoCapture(video_src)
        i = 0
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            cv2.imwrite(os.path.join(frame_dir, "frame_%06d.jpg" % i), fr)
            i += 1
        cap.release()

    pnp_errs = [float(r["pnp_error_px"]) for r in det_rows if r.get("pnp_error_px")]
    pnp_valid = sum(1 for r in det_rows if r.get("pnp_valid") == "true")

    exp = {
        "experiment_id": capture_id, "capture_id": capture_id,
        "capture_started_at": info.get("started_wall_unix_ns", (info.get("run") or {}).get("started_wall_unix_ns", "")),
        "video_path": "videos/%s.avi" % capture_id,
        "camera_serial": str(cfg.get("vid_pid", "camera")),
        "exposure_us": "%.0f" % exposure_us, "gain_db": "%.3f" % gain_db,
        "gamma": str(cfg.get("gamma", 1)), "white_balance_mode": str(cfg.get("white_balance_mode", 0)),
        "width": str(width), "height": str(height),
        "actual_fps": str(video_fps), "capture_fps": str(cfg.get("capture_fps", "")),
        "delivered_fps": str(info.get("processing_fps", cfg.get("delivered_fps", ""))),
        "video_fps": str(video_fps),
        "yolo_model": yolo_model,
        "score_threshold": "%.3f" % score_thr, "nms_threshold": "%.3f" % nms_thr,
        "min_confidence": "%.3f" % min_conf,
        "use_traditional": "true" if use_trad else "false",
        "use_roi": "true" if use_roi else "false",
        "roi": json.dumps(cfg.get("roi", {})) if use_roi else "full",
        "mean_confidence": "%.6f" % statistics.mean(confs) if confs else "",
        "median_confidence": "%.6f" % statistics.median(confs) if confs else "",
        "empty_detection_ratio": "%.6f" % ((n_frames - sum(1 for r in frame_rows if int(r["detections"]) > 0)) / n_frames) if n_frames else "",
        "detection_positive": "true" if confs else "false",
        "detection_count": str(len(det_rows)), "frame_count": str(n_frames),
        "pnp_attempts": str(len(det_rows)), "pnp_valid_count": str(pnp_valid),
        "pnp_valid_ratio": "%.6f" % (pnp_valid / len(det_rows)) if det_rows else "",
        "pnp_mean_error_px": "%.4f" % statistics.mean(pnp_errs) if pnp_errs else "",
        "objective_score": "1.0", "rank": "1", "gt_available": "false",
        "experiment_status": "SUCCESS", "failure_reason": "",
    }

    with open(os.path.join(pkg, "tables", "detections.csv"), "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=DET_HEADER, lineterminator="\n", extrasaction="ignore")
        w.writeheader()
        w.writerows(det_rows)

    with open(os.path.join(pkg, "tables", "all_experiments.csv"), "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=EXP_HEADER, lineterminator="\n", extrasaction="ignore")
        w.writeheader()
        w.writerow({k: exp.get(k, "") for k in EXP_HEADER})

    with open(os.path.join(pkg, "tables", "frame_metrics.csv"), "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["experiment_id", "capture_id", "frame_id", "detections",
                                          "mean_confidence", "loop_ms", "image_age_ms"],
                           lineterminator="\n", extrasaction="ignore")
        w.writeheader()
        w.writerows(frame_rows)

    with open(os.path.join(pkg, "tables", "capture_parameters.csv"), "w", encoding="utf-8", newline="") as f:
        f.write("capture_id,video_path,frames,width,height,exposure_us,gain_db\n")
        f.write("%s,videos/%s.avi,%d,%s,%s,%.0f,%.3f\n" % (
            capture_id, capture_id, n_frames, exp["width"], exp["height"], exposure_us, gain_db))

    with open(os.path.join(pkg, "tables", "recognition_parameters.csv"), "w", encoding="utf-8", newline="") as f:
        f.write("recognition_id,score_threshold,nms_threshold,min_confidence,use_traditional,use_roi\n")
        f.write("%s,%.3f,%.3f,%.3f,%s,%s\n" % (
            capture_id, score_thr, nms_thr, min_conf, use_trad, use_roi))

    with open(os.path.join(pkg, "tables", "image_stats.csv"), "w", encoding="utf-8", newline="") as f:
        f.write("capture_id,frame_id,time_s,mean_brightness\n")

    with open(os.path.join(pkg, "tables", "roi_metrics.csv"), "w", encoding="utf-8", newline="") as f:
        f.write("experiment_id,capture_id,frame_id,detection_id\n")

    def q(x):
        return "%.3f" % x if x is not None else ""

    loop_med = statistics.median(loop_list) if loop_list else None
    loop_p95 = loop_list[int(0.95 * (len(loop_list) - 1))] if len(loop_list) > 1 else (loop_list[0] if loop_list else None)
    age_med = statistics.median(age_list) if age_list else None

    json.dump({
        "schema": "auto_debug_package", "version": 1, "package_id": package_id,
        "created_at": datetime.now().strftime("%Y-%m-%dT%H:%M:%S"),
        "camera_connected": info.get("source_kind") != "video",
        "camera": {"model": cfg.get("camera_name", "camera"), "serial": str(cfg.get("vid_pid", "")),
                   "width": int(exp["width"]), "height": int(exp["height"])},
        "counts": {"captures_requested": 1, "captures_done": 1,
                   "experiments_total": 1, "experiments_success": 1},
        "gt_available": False, "experiment_status": "SUCCESS",
        "model": {"name": cfg.get("yolo_name", "yolov5"), "path": yolo_model},
        "source": {"session": sid, "note": "live/debug session converted to workbench package"},
    }, open(os.path.join(pkg, "manifest.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump({"schema": "auto_debug_camera_info", "model": cfg.get("camera_name", "camera"),
               "serial": str(cfg.get("vid_pid", "")), "width": int(exp["width"]), "height": int(exp["height"])},
              open(os.path.join(pkg, "camera_info.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump({capture_id: {"capture_id": capture_id, "video_path": "videos/%s.avi" % capture_id,
                            "frame_dir": "videos/%s" % capture_id, "frames": n_frames,
                            "width": int(exp["width"]), "height": int(exp["height"]), "actual_fps": video_fps}},
              open(os.path.join(pkg, "captures.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump({capture_id: exp}, open(os.path.join(pkg, "experiments.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    json.dump({"requested_exposure_us": [exposure_us], "requested_gain_db": [gain_db],
               "executed_exposure_us": [exposure_us], "executed_gain_db": [gain_db], "search_mode": "live"},
              open(os.path.join(pkg, "parameter_space.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump({"enabled": True, "method": "cv2.solvePnP(SOLVEPNP_IPPE) + cv2.projectPoints",
               "frame": "camera", "max_error_px": 5.0,
               "armor_model": {"lightbar_length_m": LIGHTBAR, "small_armor_width_m": SMALL_W, "big_armor_width_m": BIG_W},
               "camera_matrix": K.reshape(-1).tolist(), "distort_coeffs": D.reshape(-1).tolist()},
              open(os.path.join(pkg, "pnp_info.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump({"experiments_total": 1, "experiments_success": 1, "experiments_failed": 0,
               "captures_requested": 1, "captures_done": 1, "gt_available": False,
               "detection_positive_experiments": 1 if confs else 0,
               "frames": n_frames, "detections": len(det_rows),
               "timing_loop_ms_median": q(loop_med), "timing_loop_ms_p95": q(loop_p95),
               "timing_image_age_ms_median": q(age_med),
               "pnp_valid": pnp_valid, "pnp_attempts": len(det_rows)},
              open(os.path.join(pkg, "results", "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump([{"rank": 1, "experiment_id": capture_id, "capture_id": capture_id,
                "objective_score": 1.0, "mean_confidence": exp["mean_confidence"], "empty_detection_ratio": 0}],
              open(os.path.join(pkg, "results", "ranking.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump({"experiment_id": capture_id, "capture_id": capture_id, "objective_score": 1.0,
               "camera": {"exposure_us": exposure_us, "gain_db": gain_db},
               "yolo": {"score_threshold": score_thr, "nms_threshold": nms_thr, "min_confidence": min_conf,
                        "use_traditional": use_trad, "use_roi": use_roi}, "gt_available": False,
               "ranking_basis": "single live/debug session; no sweep"},
              open(os.path.join(pkg, "results", "best_parameters.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    json.dump({"gt_available": False, "reason": "live session has no GT", "boxes": []},
              open(os.path.join(pkg, "annotations", "ground_truth.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    archive = os.path.join(args.out, package_id)
    shutil.make_archive(archive, "zip", args.out, package_id)
    print("package:", pkg)
    print("zip:", archive + ".zip")
    print("frames=%d detections=%d pnp_valid=%d/%d loop_ms_median=%s image_age_ms_median=%s" % (
        n_frames, len(det_rows), pnp_valid, len(det_rows), q(loop_med), q(age_med)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
