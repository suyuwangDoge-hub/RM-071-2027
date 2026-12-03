#!/usr/bin/env python3
"""Plot existing numeric UDP/JSONL telemetry without touching CAN or motor control."""

import argparse
import csv
import html
import json
import math
from pathlib import Path
import socket
import time


def numeric(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def enabled(value):
    return value is True or value == 1


def split_escaped(text, separator, limit=None):
    positions, index = [], 0
    while index < len(text):
        if text[index] == "\\":
            index += 2
            continue
        if text[index] == separator:
            positions.append(index)
            if limit is not None and len(positions) >= limit:
                break
        index += 1
    parts, previous = [], 0
    for index in positions:
        parts.append(text[previous:index])
        previous = index + 1
    parts.append(text[previous:])
    return parts


def unescape(text):
    result, index = [], 0
    while index < len(text):
        if text[index] == "\\":
            index += 1
            if index == len(text):
                raise ValueError("trailing escape")
        result.append(text[index])
        index += 1
    return "".join(result)


def parse_influx(packet):
    """Decode this project's numeric line protocol; publisher timestamps are not used."""
    result = {}
    for line in packet.decode("utf-8").splitlines():
        if not line.strip():
            continue
        pieces = split_escaped(line, " ", 1)
        if len(pieces) != 2:
            raise ValueError("missing measurement/field separator")
        measurement = unescape(pieces[0])
        fields = split_escaped(pieces[1], " ", 1)[0]
        for entry in split_escaped(fields, ","):
            pair = split_escaped(entry, "=", 1)
            if len(pair) != 2:
                raise ValueError("missing field assignment")
            key, raw = unescape(pair[0]), pair[1]
            if raw.lower() in ("true", "t", "false", "f"):
                value = raw.lower() in ("true", "t")
            elif raw.startswith('"'):
                continue
            else:
                try:
                    value = int(raw[:-1]) if raw.endswith("i") else float(raw)
                except ValueError as error:
                    raise ValueError("non-numeric field") from error
                if not numeric(value):
                    raise ValueError("non-finite numeric field")
            result[measurement + "/" + key] = value
    if not result:
        raise ValueError("no numeric fields")
    return result


def capture_udp(output, duration, port):
    if not numeric(duration) or duration <= 0 or not isinstance(port, int) or not 1 <= port <= 65535:
        raise ValueError("listen duration must be positive and port must be 1..65535")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    target = output / "telemetry.jsonl"
    if target.exists():
        raise FileExistsError("refusing to replace capture " + str(target))
    status = {"listen_address": "127.0.0.1", "port": port, "requested_seconds": duration,
              "packets_received": 0, "records_written": 0, "parse_failures": 0, "packet_loss": None,
              "time_semantics": "host monotonic receive time; not device sample time or actuation time",
              "finish_state": "running"}
    start, last_flush = time.monotonic(), time.monotonic()
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
    receiver.settimeout(.2)
    try:
        try:
            receiver.bind(("127.0.0.1", port))
        except OSError as error:
            raise RuntimeError(f"Cannot bind UDP localhost:{port}: {error}. Existing listener was not stopped.") from error
        status["receive_buffer_bytes"] = receiver.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
        with target.open("x", encoding="utf-8", buffering=65536) as stream:
            while time.monotonic() - start < duration:
                try:
                    packet, _ = receiver.recvfrom(65535)
                except socket.timeout:
                    continue
                received = time.monotonic_ns()
                status["packets_received"] += 1
                try:
                    fields = parse_influx(packet)
                except (ValueError, UnicodeError):
                    status["parse_failures"] += 1
                    continue
                stream.write(json.dumps({"host_receive_ns": received, "fields": fields}, allow_nan=False) + "\n")
                status["records_written"] += 1
                if time.monotonic() - last_flush >= 1:
                    stream.flush()
                    last_flush = time.monotonic()
        status["finish_state"] = "normal"
    except KeyboardInterrupt:
        status["finish_state"] = "interrupted"
    except Exception as error:
        status["finish_state"] = "failed"
        status["last_error"] = str(error)
        raise
    finally:
        receiver.close()
        status["elapsed_seconds"] = time.monotonic() - start
        (output / "capture_status.json").write_text(json.dumps(status, indent=2), encoding="utf-8")
    return target


def normalize(fields):
    return {key[7:] if key.startswith("vision/") else key: value for key, value in fields.items()
            if isinstance(key, str) and (numeric(value) or isinstance(value, bool))}


def wrap_degrees(value):
    return (value + 180) % 360 - 180


def from_run(run_dir, output):
    """Project already-recorded numeric snapshots onto their recorded host timeline."""
    import sqlite3
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    target = output / "telemetry.jsonl"
    if target.exists():
        raise FileExistsError("refusing to replace converted telemetry " + str(target))
    database = sqlite3.connect("")
    database.execute("CREATE TABLE events(kind TEXT, identity TEXT, stamp INTEGER, fields TEXT, UNIQUE(kind,identity))")
    problems = 0
    def flatten(value, prefix, result):
        for key, child in value.items():
            path = prefix + "/" + key
            if isinstance(child, dict):
                flatten(child, path, result)
            elif numeric(child) or isinstance(child, bool):
                result[path] = child
    try:
        with (Path(run_dir) / "frames.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    frame = json.loads(line)
                    if not isinstance(frame, dict):
                        raise ValueError("frame must be object")
                except ValueError:
                    problems += 1
                    continue
                command = frame.get("command_snapshot")
                if isinstance(command, dict) and isinstance(command.get("generated_host_steady_ns"), int):
                    fields = {"vision/debug/command_valid": command.get("control"),
                              "vision/debug/cmd_yaw_rad": command.get("yaw_rad"),
                              "vision/debug/cmd_pitch_rad": command.get("pitch_rad")}
                    fields = {key: value for key, value in fields.items() if numeric(value) or isinstance(value, bool)}
                    stamp = command["generated_host_steady_ns"]
                    database.execute("INSERT OR IGNORE INTO events VALUES(?,?,?,?)", ("command_generation", str(stamp), stamp, json.dumps(fields)))
                communication = frame.get("communication")
                stamp = frame.get("communication_snapshot_observed_host_ns")
                if isinstance(communication, dict) and isinstance(stamp, int):
                    fields = {}
                    flatten(communication, "project", fields)
                    if fields:
                        identity = str(communication["elapsed_s"]) if numeric(communication.get("elapsed_s")) else json.dumps(fields, sort_keys=True)
                        database.execute("INSERT OR IGNORE INTO events VALUES(?,?,?,?)", ("first_comm_observation", identity, stamp, json.dumps(fields)))
        database.execute("CREATE INDEX event_time ON events(stamp)")
        with target.open("x", encoding="utf-8") as stream:
            for kind, stamp, fields in database.execute("SELECT kind,stamp,fields FROM events ORDER BY stamp,kind"):
                stream.write(json.dumps({"host_receive_ns": stamp, "timestamp_semantics": kind, "fields": json.loads(fields)}) + "\n")
        provenance = {"source": str(Path(run_dir).resolve()), "invalid_or_partial_lines": problems,
                      "time_semantics": "recorded host command generation times and first host observation of each communication snapshot; not UDP receipt or MCU execution time",
                      "deduplication": "command generation host stamp; communication elapsed_s when available, otherwise identical numeric snapshot",
                      "communication_limitation": "feedback validity is the publisher snapshot flag; snapshot acquisition/source sample times are not available and observation may lag publication"}
        (output / "feedback_source.json").write_text(json.dumps(provenance, indent=2), encoding="utf-8")
        return target, provenance
    finally:
        database.close()


def analyze(input_path, output, max_age_ms=100, pitch_sign="unknown", provenance=None):
    """CSV is streamed; only a bounded chart sample and numeric error samples are retained."""
    if not numeric(max_age_ms) or max_age_ms <= 0 or pitch_sign not in ("unknown", "same", "opposite"):
        raise ValueError("invalid age or pitch convention")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    state, feedback, rows, problems = {}, None, [], {"invalid_json": 0, "invalid_record": 0, "out_of_order": 0}
    first_ns = previous_ns = None
    tx_events = matched = invalid_control = stale_feedback = unknown_tx = blocked = 0
    blocked_at = None
    command_range, feedback_range = [None, None], [None, None]
    unwrapped = {"tx": None, "feedback": None}
    selected_fields = {"cmd_yaw", "cmd_pitch", "debug/cmd_yaw_rad", "debug/cmd_pitch_rad", "debug/command_valid",
                       "project/feedback/valid", "project/feedback/yaw", "project/feedback/pitch",
                       "project/tx/yaw", "project/tx/pitch", "project/tx/valid", "project/tx/control", "project/tx/age_ms",
                       "project/comm/tx_enabled", "project/comm/tx_blocked", "project/comm/tx_failed", "project/comm/tx_submitted"}
    headers = ["time_s", "event", "command_yaw_deg", "command_pitch_deg", "tx_yaw_deg", "tx_pitch_deg",
               "feedback_yaw_deg", "feedback_pitch_deg", "feedback_age_ms", "control_valid", "tx_enabled",
               "tx_age_ms", "yaw_error_deg", "pitch_error_deg", "comparison_status"]
    # Error samples stay on disk; chart samples are capped at 1000 rows.
    import sqlite3
    database = sqlite3.connect("")
    database.execute("CREATE TABLE errors(axis TEXT,value REAL)")
    total_rows = 0
    chart_stride = 1
    try:
        with Path(input_path).open(encoding="utf-8") as source, (output / "feedback.csv").open("w", newline="", encoding="utf-8") as sink:
            csv_writer = csv.DictWriter(sink, fieldnames=headers)
            csv_writer.writeheader()
            for line in source:
                try:
                    record = json.loads(line)
                except ValueError:
                    problems["invalid_json"] += 1
                    continue
                if not isinstance(record, dict) or not isinstance(record.get("host_receive_ns"), int) or isinstance(record["host_receive_ns"], bool) or record["host_receive_ns"] < 0 or not isinstance(record.get("fields"), dict):
                    problems["invalid_record"] += 1
                    continue
                stamp = record["host_receive_ns"]
                fields = {key: value for key, value in normalize(record["fields"]).items() if key in selected_fields}
                if previous_ns is not None and stamp < previous_ns:
                    problems["out_of_order"] += 1
                    continue
                first_ns = stamp if first_ns is None else first_ns
                previous_ns = stamp
                for key, value in fields.items():
                    if key in ("project/comm/tx_blocked", "project/comm/tx_failed") and key in state and value > state[key][0]:
                        blocked_at = stamp
                    state[key] = (value, stamp)
                if "project/feedback/valid" in fields:
                    if enabled(fields["project/feedback/valid"]) and numeric(fields.get("project/feedback/yaw")):
                        feedback = {"stamp": stamp, "yaw": math.degrees(fields["project/feedback/yaw"]),
                                    "pitch": math.degrees(fields["project/feedback/pitch"]) if numeric(fields.get("project/feedback/pitch")) else None}
                    else:
                        feedback = None
                event = "transmitted_snapshot" if "project/tx/yaw" in fields else "prepared_command" if "cmd_yaw" in fields or "debug/cmd_yaw_rad" in fields else "feedback" if "project/feedback/valid" in fields else None
                if event is None:
                    continue
                def current(key):
                    value, when = state.get(key, (None, None))
                    return value if when is not None and (stamp - when) / 1e6 <= max_age_ms else None
                command_yaw = current("debug/cmd_yaw_rad")
                command_yaw = math.degrees(command_yaw) if numeric(command_yaw) else current("cmd_yaw")
                command_pitch = current("debug/cmd_pitch_rad")
                command_pitch = math.degrees(command_pitch) if numeric(command_pitch) else current("cmd_pitch")
                tx_yaw, tx_pitch = current("project/tx/yaw"), current("project/tx/pitch")
                tx_yaw = math.degrees(tx_yaw) if numeric(tx_yaw) else None
                tx_pitch = math.degrees(tx_pitch) if numeric(tx_pitch) else None
                age = (stamp - feedback["stamp"]) / 1e6 if feedback else None
                fresh_feedback = feedback is not None and 0 <= age <= max_age_ms
                tx_age = current("project/tx/age_ms")
                row = {"time_s": (stamp - first_ns) / 1e9, "event": event,
                       "command_yaw_deg": command_yaw, "command_pitch_deg": command_pitch,
                       "tx_yaw_deg": tx_yaw, "tx_pitch_deg": tx_pitch,
                       "feedback_yaw_deg": feedback["yaw"] if fresh_feedback else None,
                       "feedback_pitch_deg": feedback["pitch"] if fresh_feedback else None,
                       "feedback_age_ms": age, "control_valid": current("project/tx/control") if event == "transmitted_snapshot" else current("debug/command_valid"),
                       "tx_enabled": current("project/comm/tx_enabled"), "tx_age_ms": tx_age,
                       "yaw_error_deg": None, "pitch_error_deg": None, "comparison_status": "curve_only_no_transmitted_snapshot"}
                if event == "transmitted_snapshot":
                    tx_events += 1
                    debug_valid = current("debug/command_valid")
                    valid = enabled(current("project/tx/control")) and enabled(current("project/tx/valid")) and debug_valid not in (False, 0) and tx_yaw is not None
                    if not valid:
                        invalid_control += 1
                        row["comparison_status"] = "invalid_control_or_tx_snapshot"
                    elif current("project/comm/tx_enabled") != 1 or blocked_at is not None and (stamp - blocked_at) / 1e6 <= max_age_ms:
                        blocked += 1
                        row["comparison_status"] = "tx_disabled_unknown_or_blocked_window"
                    elif not numeric(tx_age) or tx_age < 0 or tx_age > max_age_ms:
                        unknown_tx += 1
                        row["comparison_status"] = "stale_or_missing_tx_age"
                    elif not fresh_feedback:
                        stale_feedback += 1
                        row["comparison_status"] = "stale_or_missing_valid_feedback"
                    else:
                        matched += 1
                        row["comparison_status"] = "host_snapshot_angle_comparison_only"
                        row["yaw_error_deg"] = wrap_degrees(tx_yaw - feedback["yaw"])
                        database.execute("INSERT INTO errors VALUES('yaw',?)", (abs(row["yaw_error_deg"]),))
                        if pitch_sign != "unknown" and tx_pitch is not None and feedback["pitch"] is not None:
                            actual = feedback["pitch"] * (1 if pitch_sign == "same" else -1)
                            row["pitch_error_deg"] = tx_pitch - actual
                            database.execute("INSERT INTO errors VALUES('pitch',?)", (abs(row["pitch_error_deg"]),))
                        for name, limits, value in (("tx", command_range, tx_yaw), ("feedback", feedback_range, feedback["yaw"])):
                            previous = unwrapped[name]
                            continuous = value if previous is None else previous[1] + wrap_degrees(value - previous[0])
                            unwrapped[name] = (value, continuous)
                            limits[0] = continuous if limits[0] is None else min(limits[0], continuous)
                            limits[1] = continuous if limits[1] is None else max(limits[1], continuous)
                csv_writer.writerow(row)
                total_rows += 1
                if total_rows % chart_stride == 0:
                    rows.append(row)
                if len(rows) > 1000:
                    rows = rows[::2]
                    chart_stride *= 2
        database.execute("CREATE INDEX sorted_errors ON errors(axis,value)")
        metric = {}
        for axis in ("yaw", "pitch"):
            count = database.execute("SELECT COUNT(*) FROM errors WHERE axis=?", (axis,)).fetchone()[0]
            entry = {"n": count, "absolute_error_median_deg": None, "absolute_error_p95_deg": None}
            if count:
                for key, q in (("absolute_error_median_deg", .5), ("absolute_error_p95_deg", .95)):
                    position = (count - 1) * q
                    values = [r[0] for r in database.execute("SELECT value FROM errors WHERE axis=? ORDER BY value LIMIT 2 OFFSET ?", (axis, math.floor(position)))]
                    entry[key] = values[0] + (values[-1] - values[0]) * (position - math.floor(position))
            metric[axis] = entry
        varying = matched >= 10 and command_range[0] is not None and command_range[1] - command_range[0] >= 5 and feedback_range[1] - feedback_range[0] >= 2
        summary = {"input": str(input_path), "time_semantics": "host monotonic receive timestamps, nearest past valid feedback; not synchronized device samples or motor execution times",
                   "units": {"project/feedback/yaw,pitch": "radians from normalized quaternion ZYX Euler angles", "project/tx/yaw,pitch": "radians decoded from last host-submitted frame",
                             "cmd_yaw,cmd_pitch": "legacy producer degrees using factor57.3; rad debug fields preferred", "plot": "degrees"},
                   "conventions": {"yaw_error": "wrapped transmitted yaw minus feedback yaw in [-180,180); common configured yaw frame assumed, no independent physical axis verification",
                                   "pitch": pitch_sign, "pitch_note": "default unknown: plot raw values only; no pitch error metric until physical convention is confirmed"},
                   "freshness_limit_ms": max_age_ms, "csv_rows": total_rows, "transmitted_snapshots": tx_events,
                   "matched_valid_fresh_snapshots": matched, "invalid_control": invalid_control, "disabled_unknown_or_blocked_windows": blocked,
                   "stale_or_missing_tx_age": unknown_tx, "stale_or_missing_feedback": stale_feedback, "parse_problems": problems,
                   "metrics": metric, "varying_signal_evidence": varying,
                   "following_assessment": "host_snapshot_angle_comparison_only_not_execution_proof" if varying else "insufficient_valid_varying_signal",
                   "delay_estimate_ms": None, "delay_unavailable_reason": "host receipt and publisher snapshots do not establish calibrated motor execution timing",
                   "limitations": ["Prepared commands are not proof of transmission; host-submitted frames are not MCU execution acknowledgments.",
                                   "Matching receipt times cannot identify physical tracking delay; no delay tuning is proposed.",
                                   "Telemetry has no packet sequence; network packet loss and skipped publisher states are unknown.",
                                   "Charts use bounded downsampling; CSV preserves every selected event and explicit invalid comparison status."]}
        if provenance:
            summary["source_provenance"] = provenance
            summary["time_semantics"] = provenance["time_semantics"]
        (output / "feedback_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf-8")
        render(rows, summary, output)
        return summary
    finally:
        database.close()


def render(rows, summary, output):
    charts = []
    colors = {"command": "#7d5fc4", "tx": "#dc8511", "feedback": "#087c8b"}
    for axis in ("yaw", "pitch"):
        series = [(kind, [(r["time_s"], r[f"{kind}_{axis}_deg"]) for r in rows]) for kind in colors]
        values = [v for _, points in series for _, v in points if numeric(v)]
        if not values:
            charts.append(f"<h2>{axis} (degrees)</h2><p>No angle samples available.</p>")
            continue
        tmax = max((r["time_s"] for r in rows), default=1)
        low, high = min(values), max(values)
        paths = []
        for kind, points in series:
            chunks, chunk = [], []
            previous_value = None
            for t, value in points:
                if numeric(value):
                    if axis == "yaw" and previous_value is not None and abs(value - previous_value) > 180 and chunk:
                        chunks.append(chunk)
                        chunk = []
                    chunk.append((45 + 900 * t / max(tmax, .001), 170 - 140 * (value - low) / max(high - low, .001)))
                    previous_value = value
                elif chunk:
                    chunks.append(chunk)
                    chunk = []
                    previous_value = None
            if chunk:
                chunks.append(chunk)
            for chunk in chunks:
                coords = " ".join(f"{x:.2f},{y:.2f}" for x, y in chunk)
                paths.append(f'<polyline points="{coords}" fill="none" stroke="{colors[kind]}" stroke-width="1.5"/>')
        charts.append(f'<h2>{axis} (degrees)</h2><svg viewBox="0 0 1000 200" role="img" aria-label="{axis} angles"><text x="5" y="18">{high:.4g}</text><text x="5" y="175">{low:.4g}</text>{"".join(paths)}<text x="45" y="198">0s</text><text x="900" y="198">{tmax:.3f}s</text></svg>')
    body = f'''<!doctype html><html lang="en"><meta charset="utf-8"><title>Passive command/feedback curves</title>
<style>body{{font:15px system-ui;max-width:1100px;margin:25px auto;padding:15px}}svg,pre{{background:#f2f5f7;width:100%}}pre{{overflow:auto}}span{{padding-right:20px}}</style>
<h1>Passive command and feedback curves</h1><p>Recorded host timeline; source timing semantics are stated below. This page sends no commands and does not verify MCU execution.</p>
<p><span style="color:{colors['command']}">prepared command</span><span style="color:{colors['tx']}">last host-transmitted setpoint</span><span style="color:{colors['feedback']}">valid fresh quaternion feedback</span></p>
{''.join(charts)}<p><a href="feedback.csv">Full CSV with validity and comparison reasons</a></p><pre>{html.escape(json.dumps(summary, indent=2, allow_nan=False))}</pre></html>'''
    (output / "feedback.html").write_text(body, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, nargs="?")
    parser.add_argument("--from-run", type=Path, metavar="RUN_DIR")
    parser.add_argument("--listen", type=float, metavar="SECONDS")
    parser.add_argument("--port", type=int, default=9870)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-age-ms", type=float, default=100)
    parser.add_argument("--pitch-sign", choices=("unknown", "same", "opposite"), default="unknown")
    args = parser.parse_args()
    if sum(value is not None for value in (args.input, args.listen, args.from_run)) != 1:
        parser.error("provide exactly one input JSONL path, --listen=SECONDS, or --from-run=RUN_DIR")
    provenance = None
    if args.from_run:
        path, provenance = from_run(args.from_run, args.output)
    else:
        path = capture_udp(args.output, args.listen, args.port) if args.listen is not None else args.input
    summary = analyze(path, args.output, args.max_age_ms, args.pitch_sign, provenance)
    print(json.dumps({"csv_rows": summary["csv_rows"], "matched_valid_fresh_snapshots": summary["matched_valid_fresh_snapshots"], "report": str(args.output / "feedback.html")}))


if __name__ == "__main__":
    main()
