#!/usr/bin/env python3
"""Run the Auto_debug YOLOv5 OpenVINO model over a video and dump detections.

Outputs detections.csv (no experiment_id; one capture) and per-frame JPEGs so the
Workbench autotune page can display them. Mirrors tasks/auto_aim/yolos/yolov5.cpp
for postprocess order: corners (0,1),(6,7),(4,5),(2,3), objectness at column 8,
color 9..12, class 13..21, then NMS and name/confidence filtering.
"""
import argparse
import csv
import os

import cv2
import numpy as np
import openvino as ov
import yaml

NAMES = ["one", "two", "three", "four", "five", "sentry", "outpost", "base", "not_armor"]


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--video", required=True)
    parser.add_argument("--config", default="configs/auto_yolo.yaml")
    parser.add_argument("--out", required=True)
    parser.add_argument("--frames", required=True)
    parser.add_argument("--score", type=float, default=0.2)
    parser.add_argument("--nms", type=float, default=0.3)
    parser.add_argument("--min-conf", type=float, default=0.8)
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args()

    cfg = yaml.safe_load(open(args.config, encoding="utf-8"))
    model_path = cfg["yolov5_model_path"]
    core = ov.Core()
    model = core.read_model(model_path)
    compiled = core.compile_model(model, cfg.get("device", "CPU"))
    input_port = compiled.input(0)
    output_port = compiled.output(0)

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise SystemExit("cannot open video: " + args.video)
    os.makedirs(args.frames, exist_ok=True)

    rows = []
    frame_id = 0
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            break
        if args.max_frames and frame_id >= args.max_frames:
            break
        h, w = frame.shape[:2]
        scale = min(640.0 / h, 640.0 / w)
        nh, nw = int(h * scale), int(w * scale)
        canvas = np.zeros((640, 640, 3), np.uint8)
        canvas[:nh, :nw] = cv2.resize(frame, (nw, nh))
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        blob = rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        arr = compiled([blob])[output_port][0]

        boxes, scores, points, names, colors, types = [], [], [], [], [], []
        for row in arr:
            score = float(sigmoid(row[8]))
            if score < args.score:
                continue
            color_id = int(np.argmax(row[9:13]))
            num_id = int(np.argmax(row[13:22]))
            pts = [
                (float(row[0]) / scale, float(row[1]) / scale),
                (float(row[6]) / scale, float(row[7]) / scale),
                (float(row[4]) / scale, float(row[5]) / scale),
                (float(row[2]) / scale, float(row[3]) / scale),
            ]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            box = (int(min(xs)), int(min(ys)), int(max(xs) - min(xs)), int(max(ys) - min(ys)))
            name = "sentry" if num_id == 0 else (NAMES[num_id] if num_id > 5 else NAMES[num_id - 1])
            if name == "not_armor" or score <= args.min_conf:
                continue
            boxes.append(box)
            scores.append(score)
            points.append(pts)
            names.append(name)
            colors.append("blue" if color_id == 0 else ("red" if color_id == 1 else "extinguish"))
            types.append("big" if num_id == 1 else "small")

        indices = cv2.dnn.NMSBoxes(boxes, scores, args.score, args.nms) if boxes else []
        for i, idx in enumerate(np.array(indices).reshape(-1)):
            idx = int(idx)
            x, y, bw, bh = boxes[idx]
            pts = points[idx]
            rows.append(
                [
                    frame_id, i, f"{scores[idx]:.10f}", names[idx], colors[idx], types[idx],
                    x, y, bw, bh,
                    f"{pts[0][0]:.6f}", f"{pts[0][1]:.6f}", f"{pts[1][0]:.6f}", f"{pts[1][1]:.6f}",
                    f"{pts[2][0]:.6f}", f"{pts[2][1]:.6f}", f"{pts[3][0]:.6f}", f"{pts[3][1]:.6f}",
                ]
            )
        cv2.imwrite(os.path.join(args.frames, f"frame_{frame_id:04d}.jpg"), frame,
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
        frame_id += 1

    header = ["frame_id", "detection_id", "confidence", "name", "color", "type",
              "bbox_x", "bbox_y", "bbox_w", "bbox_h",
              "x1", "y1", "x2", "y2", "x3", "y3", "x4", "y4"]
    with open(args.out, "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(header)
        writer.writerows(rows)
    print("frames", frame_id, "detections", len(rows), "csv", args.out)


if __name__ == "__main__":
    main()
