"""Offline PnP reprojection for an existing Auto_debug package.

Reads tables/detections.csv, solves PnP (IPPE) per detection with the calibrated
intrinsics and the physical armor rectangle, then rewrites the CSV with the same
pnp_* columns the online Auto_debug build writes:
  pnp_valid, pnp_x1..pnp_y4, pnp_error_px, pnp_tx, pnp_ty, pnp_tz

It also back-fills the per-experiment aggregates in tables/all_experiments.csv
(pnp_attempts / pnp_valid_count / pnp_valid_ratio / pnp_mean_error_px) and writes
pnp_info.json, so the Workbench shows the green PnP overlay and the summary
columns without re-running the camera sweep.

Usage:
  python3 add_pnp_offline.py [--csv PATH] [--cal PATH] [--max-error 5.0] [--no-backup]
"""
import argparse
import csv
import json
import os
import shutil
import statistics
import sys

import cv2
import numpy as np
import yaml

LIGHTBAR = 0.056
SMALL_W = 0.135
BIG_W = 0.230
NEW_COLS = ["pnp_valid", "pnp_x1", "pnp_y1", "pnp_x2", "pnp_y2", "pnp_x3", "pnp_y3",
            "pnp_x4", "pnp_y4", "pnp_error_px", "pnp_tx", "pnp_ty", "pnp_tz"]
AGG_COLS = ["pnp_attempts", "pnp_valid_count", "pnp_valid_ratio", "pnp_mean_error_px"]


def object_points(kind):
    width = BIG_W if kind == "big" else SMALL_W
    return np.array([
        [0, width / 2, LIGHTBAR / 2],
        [0, -width / 2, LIGHTBAR / 2],
        [0, -width / 2, -LIGHTBAR / 2],
        [0, width / 2, -LIGHTBAR / 2],
    ], dtype=np.float64)


def read_table(path):
    with open(path, encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        header = list(reader.fieldnames or [])
        rows = list(reader)
    return header, rows


def write_table(path, header, rows):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=header, lineterminator="\n",
                                extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)
    os.replace(tmp, path)


def solve_rows(rows, K, D, max_error):
    errors = []
    failed = 0
    for row in rows:
        try:
            image_points = np.array([
                [float(row["x1"]), float(row["y1"])],
                [float(row["x2"]), float(row["y2"])],
                [float(row["x3"]), float(row["y3"])],
                [float(row["x4"]), float(row["y4"])],
            ], dtype=np.float64).reshape(-1, 1, 2)
        except (KeyError, TypeError, ValueError):
            failed += 1
            row["pnp_valid"] = "false"
            continue
        obj = object_points(row.get("type", "small")).reshape(-1, 1, 3)
        ok, rvec, tvec = cv2.solvePnP(obj, image_points, K, D, flags=cv2.SOLVEPNP_IPPE)
        if not ok or tvec[2, 0] <= 0:
            failed += 1
            row["pnp_valid"] = "false"
            continue
        projected, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        projected = projected.reshape(-1, 2)
        error = float(np.linalg.norm(projected - image_points.reshape(-1, 2), axis=1).mean())
        errors.append(error)
        valid = error <= max_error
        for index in range(4):
            row["pnp_x%d" % (index + 1)] = "%.6f" % projected[index, 0]
            row["pnp_y%d" % (index + 1)] = "%.6f" % projected[index, 1]
        row["pnp_valid"] = "true" if valid else "false"
        row["pnp_error_px"] = "%.4f" % error
        row["pnp_tx"] = "%.6f" % tvec[0, 0]
        row["pnp_ty"] = "%.6f" % tvec[1, 0]
        row["pnp_tz"] = "%.6f" % tvec[2, 0]
    return errors, failed


def summarize(rows):
    stats = {}
    errors = []
    valid = 0
    failed = 0
    for row in rows:
        experiment = row.get("experiment_id", "")
        entry = stats.setdefault(experiment, {"attempts": 0, "valid": 0, "errors": []})
        entry["attempts"] += 1
        raw = row.get("pnp_error_px", "")
        if raw in ("", None):
            failed += 1
            continue
        try:
            error = float(raw)
        except ValueError:
            failed += 1
            continue
        entry["errors"].append(error)
        errors.append(error)
        if str(row.get("pnp_valid", "")).strip().lower() != "false":
            entry["valid"] += 1
            valid += 1
    return stats, errors, valid, failed


def update_all_experiments(package_dir, stats, backup):
    path = os.path.join(package_dir, "tables", "all_experiments.csv")
    if not os.path.exists(path):
        return False
    header, rows = read_table(path)
    if not rows:
        return False
    if backup:
        bak = path + ".before_pnp"
        if not os.path.exists(bak):
            shutil.copy2(path, bak)
    for column in AGG_COLS:
        if column not in header:
            header.append(column)
    for row in rows:
        entry = stats.get(row.get("experiment_id", ""))
        if not entry:
            continue
        attempts = entry["attempts"]
        valid = entry["valid"]
        errors = entry["errors"]
        row["pnp_attempts"] = str(attempts)
        row["pnp_valid_count"] = str(valid)
        row["pnp_valid_ratio"] = "%.6f" % (valid / attempts) if attempts else ""
        row["pnp_mean_error_px"] = "%.4f" % (sum(errors) / len(errors)) if errors else ""
    write_table(path, header, rows)
    return True


def write_pnp_info(package_dir, args, K, D, total, errors, valid):
    info = {
        "enabled": True,
        "calibration": args.cal,
        "method": "offline tools/add_pnp_offline.py: cv::solvePnP(SOLVEPNP_IPPE) + cv::projectPoints",
        "frame": "camera (image space only; no gimbal/world transform)",
        "max_error_px": args.max_error,
        "camera_matrix": K.reshape(-1).tolist(),
        "distort_coeffs": D.reshape(-1).tolist(),
        "armor_model": {"lightbar_length_m": LIGHTBAR,
                        "small_armor_width_m": SMALL_W,
                        "big_armor_width_m": BIG_W},
        "rows": total,
        "solved": len(errors),
        "valid": valid,
    }
    if errors:
        ordered = sorted(errors)
        info["error_px"] = {
            "median": round(statistics.median(ordered), 2),
            "p95": round(ordered[int(0.95 * (len(ordered) - 1))], 2),
            "max": round(ordered[-1], 2),
        }
    with open(os.path.join(package_dir, "pnp_info.json"), "w", encoding="utf-8") as handle:
        json.dump(info, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


def main():
    home = os.path.expanduser("~")
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default=os.path.join(
        home, "Debug/Auto_debug/auto_runs/AutoTuning_20261120_000442/tables/detections.csv"))
    parser.add_argument("--cal", default=os.path.join(home, "Debug/Auto_debug/configs/calibration.yaml"))
    parser.add_argument("--max-error", type=float, default=5.0)
    parser.add_argument("--no-backup", action="store_true")
    args = parser.parse_args()

    package_dir = os.path.dirname(os.path.dirname(args.csv))
    cal = yaml.safe_load(open(args.cal, encoding="utf-8"))
    K = np.array(cal["camera_matrix"], dtype=np.float64).reshape(3, 3)
    D = np.array(cal["distort_coeffs"], dtype=np.float64).reshape(1, 5)

    header, rows = read_table(args.csv)
    already = any(column in header for column in NEW_COLS)
    if already:
        print("CSV already has pnp columns; reusing them (no double-append)")
        errors = []
        for row in rows:
            raw = row.get("pnp_error_px", "")
            if raw not in ("", None):
                try:
                    errors.append(float(raw))
                except ValueError:
                    pass
    else:
        if not args.no_backup:
            backup = args.csv + ".before_pnp"
            if not os.path.exists(backup):
                shutil.copy2(args.csv, backup)
                print("backup:", backup)
        errors, failed = solve_rows(rows, K, D, args.max_error)
        for row in rows:
            for column in NEW_COLS:
                row.setdefault(column, "")
        write_table(args.csv, header + NEW_COLS, rows)

    stats, all_errors, valid, failed = summarize(rows)
    updated = update_all_experiments(package_dir, stats, not args.no_backup)
    write_pnp_info(package_dir, args, K, D, len(rows), all_errors, valid)

    print("rows:", len(rows), "solved:", len(all_errors), "failed:", failed,
          "valid(<=%.1fpx):" % args.max_error, valid)
    if all_errors:
        ordered = sorted(all_errors)
        print("error px median=%.2f mean=%.2f p95=%.2f max=%.2f" % (
            statistics.median(ordered), statistics.mean(ordered),
            ordered[int(0.95 * (len(ordered) - 1))], ordered[-1]))
    print("aggregates:", "updated" if updated else "skipped (no all_experiments.csv)")
    print("wrote", args.csv, "and", os.path.join(package_dir, "pnp_info.json"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
