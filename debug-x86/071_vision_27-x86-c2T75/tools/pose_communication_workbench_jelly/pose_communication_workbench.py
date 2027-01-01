#!/usr/bin/env python3
"""071-vision-27 realtime T75 upper/lower communication monitor.

This program never sends CAN frames and never starts a production executable.
CAN and localhost UDP are read on separate daemon threads.  The only outbound
packets are loopback UDP requests for the already-running mt_auto_aim_debug:
live Aimer offset edits and fixed-command edits.  No history playback or
recording UI.
"""
from __future__ import annotations

import argparse
import base64
import errno
import json
import math
import re
import socket
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

try:
    import yaml
except Exception:  # PyYAML is optional for --self-test only.
    yaml = None

CAN_INTERFACE_DEFAULT = "can0"
CAN_ID_DEFAULT = 0x100
UDP_HOST_DEFAULT = "127.0.0.1"
UDP_PORT_DEFAULT = 9870
CAN_SFF_MASK = 0x7FF
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
QUAT_SCALE = 1.0e4



def finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def parse_config(path: Path) -> dict[str, Any]:
    if yaml is None:
        # Minimal scalar fallback keeps self-test and startup diagnostics usable
        # on a host without PyYAML. Nested YAML is not needed by this tool.
        data: dict[str, Any] = {}
        for line in path.read_text(encoding="utf-8").splitlines():
            line = line.split("#", 1)[0].strip()
            if ":" not in line or not line:
                continue
            key, raw = (part.strip() for part in line.split(":", 1))
            if not key or not raw:
                continue
            raw = raw.strip('"\'')
            try:
                data[key] = int(raw, 0) if raw.lower().startswith("0x") else float(raw) if any(c in raw for c in ".eE") else int(raw)
            except ValueError:
                if raw.lower() in ("true", "false"):
                    data[key] = raw.lower() == "true"
                else:
                    data[key] = raw
    else:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"configuration root is not a mapping: {path}")
    from telemetry import checked_mount
    if yaml is None:
        raise ValueError("果冻步兵窗口需要 PyYAML 读取安装矩阵")
    presets_path = path.with_name("calibration_presets.yaml")
    presets = yaml.safe_load(presets_path.read_text(encoding="utf-8"))
    jelly = presets.get("parameter3") if isinstance(presets, dict) else None
    if not isinstance(jelly, dict) or jelly.get("label") != "果冻步兵":
        raise ValueError("未找到果冻步兵标定预设，未启动专用窗口")
    # Match calibration only. Runtime exposure and offsets need not equal the preset.
    for key in ("R_gimbal2imubody", "R_camera2gimbal", "t_camera2gimbal",
                "camera_matrix", "distort_coeffs"):
        if not isinstance(data.get(key), list) or data[key] != jelly.get(key):
            raise ValueError("当前配置与果冻步兵标定不符，未启动专用窗口 (" + key + ")")
    mount = checked_mount(data["R_gimbal2imubody"])
    fixed_raw = data.get("fixed_command") or {}
    if not isinstance(fixed_raw, dict):
        raise ValueError("fixed_command must be a mapping")

    def integer(name: str, default: int) -> int:
        value = data.get(name, default)
        if isinstance(value, str):
            value = int(value, 0)
        if not isinstance(value, int) or isinstance(value, bool):
            raise ValueError(f"{name} must be an integer")
        return value
    cfg = {
        "path": str(path.resolve()),
        "feedback_profile": "parameter3",
        "R_gimbal2imubody": mount,
        "yaw_offset_deg": float(data.get("yaw_offset", 0.0)),
        "pitch_offset_deg": float(data.get("pitch_offset", 0.0)),
        "can_interface": str(data.get("can_interface", CAN_INTERFACE_DEFAULT)),
        "quaternion_canid": integer("quaternion_canid", CAN_ID_DEFAULT),
        "telemetry_port": integer("can_telemetry_port", UDP_PORT_DEFAULT),
        "live_offset_port": integer("live_offset_port", 9871),
        "fixed_command_port": integer("fixed_command_port", 9872),
        "recording_control_port": integer("recording_control_port", 9874),
        "imu_timeout_ms": integer("imu_timeout_ms", 100),
        "euler_order": "ZYX (yaw-pitch-roll)",
        "feedback_units": "project/feedback and project/tx yaw,pitch,roll are radians",
    }
    try:
        fixed_values = {
            "enabled": bool(fixed_raw.get("enabled", False)),
            "control": bool(fixed_raw.get("control", True)),
            "shoot": bool(fixed_raw.get("shoot", False)),
            "yaw_deg": float(fixed_raw.get("yaw_deg", 0.0)),
            "pitch_deg": float(fixed_raw.get("pitch_deg", 0.0)),
            "horizon_distance_m": float(fixed_raw.get("horizon_distance_m", 0.0)),
        }
    except (TypeError, ValueError) as exc:
        raise ValueError(f"fixed_command fields must be numeric: {exc}") from exc
    if not all(math.isfinite(fixed_values[k]) for k in
               ("yaw_deg", "pitch_deg", "horizon_distance_m")):
        raise ValueError("fixed_command angles and horizon_distance_m must be finite")
    cfg["fixed_command"] = fixed_values
    for name in ("yaw_offset_deg", "pitch_offset_deg"):
        if not math.isfinite(cfg[name]):
            raise ValueError(f"{name} must be finite")
    if not 0 <= cfg["quaternion_canid"] <= 0x7FF:
        raise ValueError("quaternion_canid must be a standard CAN ID")
    if cfg["imu_timeout_ms"] <= 0:
        raise ValueError("imu_timeout_ms must be positive")
    if not 1 <= cfg["telemetry_port"] <= 65535:
        raise ValueError("can_telemetry_port must be 1..65535")
    if not 1 <= cfg["live_offset_port"] <= 65535:
        raise ValueError("live_offset_port must be 1..65535")
    if not 1 <= cfg["fixed_command_port"] <= 65535:
        raise ValueError("fixed_command_port must be 1..65535")
    if not 1 <= cfg["recording_control_port"] <= 65535:
        raise ValueError("recording_control_port must be 1..65535")
    return cfg


def quaternion_from_bytes(data: bytes, dlc: int) -> dict[str, Any]:
    result: dict[str, Any] = {
        "raw_bytes": list(data[:8]), "data_hex": " ".join(f"{v:02X}" for v in data[:8]),
        "raw_i16_xyzw": None, "q_raw_wxyz": None, "norm_pre": None,
        "q_normalized_wxyz": None, "source_valid": False, "invalid_reason": None,
    }
    if dlc != 8 or len(data) < 8:
        result["invalid_reason"] = f"DLC/data length is {dlc}/{len(data)}, expected 8/8"
        return result
    x_i, y_i, z_i, w_i = struct.unpack(">hhhh", data[:8])
    q = [w_i / QUAT_SCALE, x_i / QUAT_SCALE, y_i / QUAT_SCALE, z_i / QUAT_SCALE]
    norm = math.sqrt(sum(v * v for v in q))
    result["raw_i16_xyzw"] = [x_i, y_i, z_i, w_i]
    result["q_raw_wxyz"] = q
    result["norm_pre"] = norm
    if not math.isfinite(norm) or norm <= 1e-12:
        result["invalid_reason"] = "zero or non-finite quaternion norm"
        return result
    result["q_normalized_wxyz"] = [v / norm for v in q]
    result["source_valid"] = abs(norm * norm - 1.0) <= 0.01
    if not result["source_valid"]:
        result["invalid_reason"] = "norm-squared deviation exceeds 0.01"
    return result


def euler_zyx(q: list[float] | None) -> tuple[float | None, float | None, float | None]:
    if not q:
        return None, None, None
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sin_pitch = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


def split_escaped(text: str, separator: str, limit: int | None = None) -> list[str]:
    # Avoid a Python character scan for ordinary, unescaped telemetry fields.
    if "\\" not in text and len(separator) == 1 and (limit is None or limit >= 0):
        return text.split(separator, -1 if limit is None else limit)
    positions: list[int] = []
    i = 0
    while i < len(text):
        if text[i] == "\\":
            i += 2
            continue
        if text[i] == separator and (limit is None or len(positions) < limit):
            positions.append(i)
        i += 1
    result, start = [], 0
    for p in positions:
        result.append(text[start:p])
        start = p + 1
    result.append(text[start:])
    return result


def unescape(text: str) -> str:
    if "\\" not in text:
        return text
    return re.sub(r"\\(.)", r"\1", text)


def parse_influx(packet: bytes) -> dict[str, Any]:
    fields: dict[str, Any] = {}
    for line in packet.decode("utf-8", errors="strict").splitlines():
        if not line.strip():
            continue
        pieces = split_escaped(line, " ", 1)
        if len(pieces) != 2:
            raise ValueError("missing Influx field section")
        measurement = unescape(pieces[0])
        for entry in split_escaped(split_escaped(pieces[1], " ", 1)[0], ","):
            pair = split_escaped(entry, "=", 1)
            if len(pair) != 2:
                raise ValueError("missing field assignment")
            key, raw = unescape(pair[0]), pair[1]
            if raw.lower() in ("true", "t", "false", "f"):
                value: Any = raw.lower() in ("true", "t")
            elif raw.startswith('"'):
                continue
            else:
                value = int(raw[:-1]) if raw.endswith("i") else float(raw)
                if not finite(value):
                    raise ValueError("non-finite field")
            fields[f"{measurement}/{key}"] = value
    if not fields:
        raise ValueError("empty UDP telemetry")
    return fields


class LatestQueue:
    """A bounded latest-value mailbox. Producers never wait for the GUI."""
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._items: deque[dict[str, Any]] = deque(maxlen=4096)
        self.dropped = 0

    def put(self, item: dict[str, Any]) -> None:
        with self._lock:
            if len(self._items) == self._items.maxlen:
                self.dropped += 1
            self._items.append(item)

    def drain(self) -> list[dict[str, Any]]:
        with self._lock:
            result = list(self._items)
            self._items.clear()
            return result


class CanReceiver(threading.Thread):
    def __init__(self, out: LatestQueue, interface: str, can_id: int) -> None:
        super().__init__(daemon=True)
        self.out, self.interface, self.can_id = out, interface, can_id
        self.stop_event = threading.Event()

    def run(self) -> None:
        sock: socket.socket | None = None
        try:
            sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, struct.pack("=II", self.can_id, mask))
            sock.bind((self.interface,))
            sock.settimeout(0.2)
            self.out.put({"source": "can_status", "status": "connected"})
            seq = 0
            while not self.stop_event.is_set():
                try:
                    frame = sock.recv(16)
                except socket.timeout:
                    continue
                if len(frame) < 16:
                    continue
                can_id = struct.unpack_from("=I", frame, 0)[0]
                dlc = frame[4]
                raw = bytes(frame[8:16])
                decoded = quaternion_from_bytes(raw, dlc)
                roll, pitch, yaw = euler_zyx(decoded["q_normalized_wxyz"] if decoded["source_valid"] else None)
                seq += 1
                self.out.put({
                    "source": "can", "sequence": seq, "host_monotonic_ns": time.monotonic_ns(),
                    "host_wall_ns": time.time_ns(), "can_id": can_id & 0x1FFFFFFF,
                    "dlc": dlc, "raw_frame_bytes": list(frame), "feedback_roll_deg": roll,
                    "feedback_pitch_deg": pitch, "feedback_yaw_deg": yaw, **decoded,
                })
        except Exception as exc:
            self.out.put({"source": "can_status", "status": "error", "error": str(exc)})
        finally:
            if sock is not None:
                sock.close()
            self.out.put({"source": "can_status", "status": "stopped"})

    def stop(self) -> None:
        self.stop_event.set()


class UdpReceiver(threading.Thread):
    def __init__(self, out: LatestQueue, host: str, port: int) -> None:
        super().__init__(daemon=True)
        self.out, self.host, self.port = out, host, port
        self.stop_event = threading.Event()

    def run(self) -> None:
        sock: socket.socket | None = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
            while not self.stop_event.is_set():
                try:
                    sock.bind((self.host, self.port))
                    break
                except OSError as exc:
                    if exc.errno != errno.EADDRINUSE:
                        raise
                    self.out.put({"source": "udp_status", "port": self.port, "status": "busy",
                                  "error": "端口占用，1 秒后重试"})
                    if self.stop_event.wait(1):
                        return
            if self.stop_event.is_set():
                return
            sock.settimeout(0.2)
            self.out.put({"source": "udp_status", "port": self.port, "status": "connected"})
            seq = 0
            while not self.stop_event.is_set():
                try:
                    packet, address = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                host_ns = time.monotonic_ns()
                try:
                    fields = parse_influx(packet)
                    parse_error = None
                except Exception as exc:
                    fields, parse_error = {}, str(exc)
                seq += 1
                self.out.put({
                    "source": "udp", "sequence": seq, "host_monotonic_ns": host_ns,
                    "host_wall_ns": time.time_ns(), "peer": list(address), "local_port": self.port,
                    "packet_b64": base64.b64encode(packet).decode("ascii"),
                    "packet_hex": packet.hex(" "), "fields": fields, "parse_error": parse_error,
                })
        except Exception as exc:
            self.out.put({"source": "udp_status", "port": self.port, "status": "error", "error": str(exc)})
        finally:
            if sock is not None:
                sock.close()
            self.out.put({"source": "udp_status", "port": self.port, "status": "stopped"})

    def stop(self) -> None:
        self.stop_event.set()


def run_self_test(config_path: Path | None = None) -> None:
    sample = quaternion_from_bytes(bytes.fromhex("0000000000002710"), 8)
    assert sample["source_valid"] and sample["q_normalized_wxyz"] == [1.0, 0.0, 0.0, 0.0]
    roll, pitch, yaw = euler_zyx(sample["q_normalized_wxyz"]); assert (roll, pitch, yaw) == (0.0, 0.0, 0.0)
    fields = parse_influx(b"project feedback_valid=1i,feedback_yaw=1.0,feedback_pitch=0.5")
    assert fields["project/feedback_yaw"] == 1.0
    from telemetry import Monitor, preview, wrap
    assert wrap(181) == -179
    m = Monitor({})
    m.observe(dict(source="udp", host_monotonic_ns=1, fields=parse_influx(
        b"vision/debug command_valid=1,cmd_yaw_rad=0.5,cmd_pitch_rad=0.1")))
    assert m.snapshot(2)["command_yaw_deg"] == math.degrees(0.5)
    assert m.snapshot(300000001).get("command_yaw_deg") is None
    cfg = dict(path="synthetic", yaw_offset_deg=-2, pitch_offset_deg=0)
    row = preview(cfg, (-2, 0), command=(10, 1))
    assert (row["preview_yaw_deg"], row["preview_pitch_deg"]) == (10, 1)
    if config_path:
        cfg = parse_config(config_path); assert finite(cfg["yaw_offset_deg"])
        print(json.dumps({"config": cfg, "parser": "ok"}, ensure_ascii=False))
    else:
        print("pose workbench parser self-test passed")


def create_viewer(config_path, output_root, offline=False):
    from viewer import Workbench
    cfg = parse_config(config_path)
    inbox = LatestQueue()
    receivers = []
    if not offline:
        receivers.append(CanReceiver(inbox, cfg["can_interface"], cfg["quaternion_canid"]))
        # CommandGener uses a fixed port. CBoard uses can_telemetry_port.
        for port in sorted({UDP_PORT_DEFAULT, cfg["telemetry_port"]}):
            receivers.append(UdpReceiver(inbox, UDP_HOST_DEFAULT, port))
    return Workbench(cfg, output_root, inbox, receivers)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    here = Path(__file__).resolve().parent
    candidates = [here / "standard4_T75.yaml", here.parent.parent / "configs/standard4_T75.yaml",
                  Path("configs/standard4_T75.yaml")]
    parser.add_argument("--config", type=Path, default=next((p for p in candidates if p.is_file()), None))
    parser.add_argument("--output-root", type=Path, default=Path.home() / "aimbot/experiments/pose_communication_workbench/runs")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--offline", action="store_true", help="不启动接收线程，仅查看空界面（调试）")
    args = parser.parse_args()
    if args.self_test:
        run_self_test(args.config)
        return 0
    if not args.config:
        parser.error("未找到 T75 配置，请用 --config 指定路径")
    try:
        from PyQt5.QtWidgets import QApplication
        app = QApplication.instance() or QApplication(sys.argv[:1])
        window = create_viewer(args.config, args.output_root, args.offline)
        window.show()
        return app.exec_()
    except Exception as exc:
        print(f"cannot start workbench: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
