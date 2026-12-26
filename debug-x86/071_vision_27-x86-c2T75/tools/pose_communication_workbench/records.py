"""Append-only acquisition and read-only replay of C2 session files."""
import csv
import json
import time
from datetime import datetime
from pathlib import Path
from queue import Queue, Full
from threading import Thread

from telemetry import Monitor, NS, number, pair

COLUMNS = """host_wall_iso host_wall_ns host_monotonic_ns t_s source config_path preview_source
baseline_inferred config_yaw_offset_deg config_pitch_offset_deg offline_yaw_offset_deg offline_pitch_offset_deg
target_yaw_raw_deg target_pitch_raw_deg baseline_yaw_deg baseline_pitch_deg configured_yaw_deg configured_pitch_deg
preview_yaw_deg preview_pitch_deg delta_yaw_deg delta_pitch_deg command_yaw_deg command_pitch_deg command_valid
command_sample_ns azimuth_deg line_pitch_up_deg tx_yaw_deg tx_pitch_deg tx_age_ms tx_active tx_valid tx_fresh
tx_control tx_enabled tx_sample_ns tx_hex tx_id tx_dlc tx_yaw_raw_rad tx_pitch_raw_rad
feedback_yaw_deg feedback_pitch_deg feedback_roll_deg feedback_source feedback_observed_ns
preview_error_yaw_deg preview_error_pitch_deg tx_error_yaw_deg tx_error_pitch_deg
can_id dlc data_hex q_raw_wxyz q_normalized_wxyz norm_pre can_dt_ms udp_dt_ms can_hz udp_hz reported_tx_hz reported_rx_hz
can_alive udp_alive issue queue_drops""".split()


def encode(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


class Recorder:
    """Keep disk serialization out of the receive and repaint paths."""
    def __init__(self, root, cfg):
        self.start = time.monotonic_ns()
        self.folder = root / datetime.now().strftime("pose_workbench_%Y%m%d_%H%M%S_%f")
        self.folder.mkdir(parents=True, exist_ok=False)
        self.cfg = cfg
        self.error = ""
        self.queue = Queue(32000)
        self.events = []
        meta = {"schema": 2, "config": cfg, "started_host_ns": self.start, "can_tx": False,
                "mode": "receive only", "angles": "degrees, ZYX", "raw_udp": "radians"}
        (self.folder/"metadata.json").write_text(encode(meta), encoding="utf-8")
        self.worker = Thread(target=self._write, daemon=True)
        self.worker.start()

    def add(self, channel, row):
        if not self.error:
            try:
                self.queue.put_nowait((channel, row))
            except Full:
                self.error = "磁盘队列已满，本次记录不完整"

    def _write(self):
        try:
            with (self.folder/"raw_records.jsonl").open("x", encoding="utf8") as raw, \
                 (self.folder/"derived_records.jsonl").open("x", encoding="utf8") as derived, \
                 (self.folder/"samples.csv").open("x", newline="", encoding="utf-8-sig") as table, \
                 (self.folder/"events.jsonl").open("x", encoding="utf8") as marks:
                writer = csv.DictWriter(table, fieldnames=COLUMNS, extrasaction="ignore")
                writer.writeheader()
                streams = {"raw": raw, "view": derived, "mark": marks}
                flush = time.monotonic()
                while True:
                    item = self.queue.get()
                    if item is None:
                        break
                    channel, row = item
                    if channel == "flush" or time.monotonic()-flush >= .5:
                        for stream in (raw, derived, table, marks):
                            stream.flush()
                        flush = time.monotonic()
                        if channel == "flush":
                            continue
                    streams[channel].write(encode(row) + "\n")
                    if channel == "view":
                        writer.writerow(row)
                    elif channel == "mark":
                        self.events.append(row)
                (self.folder/"events.json").write_text(encode(self.events), encoding="utf8")
        except Exception as exc:
            self.error = str(exc)

    def close(self):
        while self.worker.is_alive():
            try:
                self.queue.put(None, timeout=.25)
                break
            except Full:
                continue
        self.worker.join()


def objects(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        if path.suffix.lower() == ".csv":
            for row in csv.DictReader(f):
                for k, value in list(row.items()):
                    if not value:
                        row[k] = None
                    elif k not in ("source", "config_path", "data_hex", "tx_hex", "host_wall_iso"):
                        try:
                            row[k] = json.loads(value.lower())
                        except ValueError:
                            pass
                yield row
        elif path.suffix.lower() == ".json":
            data = json.load(f)
            yield from data if isinstance(data, list) else [data]
        else:
            for line in f:
                if line.strip():
                    yield json.loads(line)


def vision_row(obj):
    """Real mt_auto_aim_debug frame schema. A snapshot may predate its image."""
    cmd = obj.get("command_snapshot") or {}
    comm = obj.get("communication") or {}
    now = obj.get("communication_snapshot_observed_host_ns") or (
        obj.get("timestamps") or {}).get("process_timestamp_ns") or cmd.get("generated_host_steady_ns")
    if not number(now):
        raise ValueError("帧记录缺少主机观测时间")
    m = Monitor({})
    generated = cmd.get("generated_host_steady_ns")
    if number(generated):
        m.observe({"source": "udp", "host_monotonic_ns": generated, "fields": {
            "vision/debug/command_valid": cmd.get("control"),
            "vision/debug/cmd_yaw_rad": cmd.get("yaw_rad"),
            "vision/debug/cmd_pitch_rad": cmd.get("pitch_rad")}})
    fields = {f"project/{group}/{k}": v for group in ("tx", "feedback", "comm")
              for k, v in (comm.get(group) or {}).items()}
    if fields:
        m.observe({"source": "udp", "host_monotonic_ns": now, "fields": fields})
    r = m.snapshot(now)
    r.update(source="vision.jsonl", frame_id=obj.get("frame_id"), udp_alive=False, udp_hz=None)
    r["simulated_session"] = bool(comm.get("simulated"))
    if r.get("feedback_source"):
        r["feedback_source"] = "communication"
    return r


def read_history(path, cfg):
    path = Path(path)
    meta = path.with_name("metadata.json")
    context = {}
    if meta.is_file():
        config = json.loads(meta.read_text(encoding="utf-8-sig")).get("config")
        if isinstance(config, dict):
            context = {"config_yaw_offset_deg": config.get("yaw_offset_deg"),
                       "config_pitch_offset_deg": config.get("pitch_offset_deg"),
                       "config_path": config.get("path")}
    if path.name in ("vision.jsonl", "frames.jsonl"):
        snapshot = path.with_name("config_snapshot.yaml" if path.name == "vision.jsonl" else "config.yaml")
        if snapshot.is_file():
            from pose_communication_workbench import yaml
            if yaml is not None:
                config = yaml.safe_load(snapshot.read_text(encoding="utf8"))
                if isinstance(config, dict) and all(number(config.get(k)) for k in ("yaw_offset", "pitch_offset")):
                    context = {"config_yaw_offset_deg": config["yaw_offset"],
                               "config_pitch_offset_deg": config["pitch_offset"],
                               "config_path": str(snapshot.resolve())}
    monitor = Monitor(cfg)
    rows = []
    previous = None
    if path.name == "raw_records.jsonl" and path.stat().st_size == 0:
        raise ValueError("本次没有收到 CAN 或 UDP 包。查看模拟请打开 derived_records.jsonl 或 samples.csv。")
    for obj in objects(Path(path)):
        if not isinstance(obj, dict):
            continue
        if "command_snapshot" in obj or "communication" in obj:
            row = vision_row(obj)
            for key in ("config_yaw_offset_deg","config_pitch_offset_deg","config_path"):
                if key in obj:
                    row[key] = obj[key]
        elif obj.get("source") in ("can", "udp") and number(obj.get("host_monotonic_ns")):
            if obj["source"] == "can" and "raw_bytes" in obj:
                from pose_communication_workbench import quaternion_from_bytes, euler_zyx
                obj.update(quaternion_from_bytes(bytes(obj["raw_bytes"]), obj.get("dlc")))
                if obj["source_valid"]:
                    roll, pitch, yaw = euler_zyx(obj["q_normalized_wxyz"])
                    obj.update(feedback_yaw_deg=yaw, feedback_pitch_deg=pitch, feedback_roll_deg=roll)
            monitor.observe(obj)
            row = monitor.snapshot(obj["host_monotonic_ns"])
            row["source"] = "raw/" + obj["source"]
            row["host_wall_ns"] = obj.get("host_wall_ns")
        elif any(k in obj for k in ("preview_source", "target_yaw_raw_deg", "tx_yaw_deg",
                                     "feedback_yaw_deg", "command_yaw_deg")):
            row = obj.copy()
            # Old CSV did not record validity. Keep numbers visible only as unverified.
            if "tx_active" not in row and pair(row, "tx_", "_deg") is not None:
                row["tx_unverified"] = True
            if row.get("source") == "simulation":
                row["preview_source"] = "fixed"
        else:
            continue
        for k, v in context.items():
            row.setdefault(k, v)
        ns = row.get("host_monotonic_ns")
        if not number(ns):
            try:
                ns = int(datetime.fromisoformat(row["host_wall_iso"]).timestamp()*NS)
            except (KeyError, TypeError, ValueError):
                ns = (previous or 0) + 50_000_000
                row["estimated_time"] = True
            row["host_monotonic_ns"] = ns
        if previous is not None and ns < previous:
            ns = previous
        previous = ns
        if not rows:
            start = ns
        row["t_s"] = (ns-start)/NS
        rows.append(row)
    if not rows:
        raise ValueError("未找到遥测或姿态记录。纯图像文件不包含发送角。")
    return rows
