"""Time-aligned, receive-only diagnostics for the C2 T75 publisher."""
from __future__ import annotations

import math
from collections import deque

AXES = ("yaw", "pitch")
OFFSET_SCALE = math.degrees(1 / 57.3)  # Aimer.cpp uses deg / 57.3, not deg * pi / 180.
NS = 1_000_000_000


def number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


IDENTITY = (1., 0., 0., 0., 1., 0., 0., 0., 1.)


def checked_mount(values):
    """Validate a row-major rotation mapping gimbal coordinates to the IMU body."""
    if (not isinstance(values, (list, tuple)) or len(values) != 9
            or not all(number(x) for x in values)):
        raise ValueError("R_gimbal2imubody 应为 9 个有限数值")
    m = tuple(float(v) for v in values)
    a, b, c, d, e, f, g, h, i = m
    det = a*(e*i-f*h) - b*(d*i-f*g) + c*(d*h-e*g)
    if abs(det-1) > 1e-5 or any(
        abs(sum(m[3*j+k] * m[3*r+k] for k in range(3)) - (j == r)) > 1e-5
        for j in range(3) for r in range(3)
    ):
        raise ValueError("R_gimbal2imubody 不是有效旋转矩阵")
    return m


def mounted_feedback(sample, m):
    """Display only. Normalize both feedback sources into the same ZYX frame."""
    if not sample:
        return None
    q = sample.get("q_normalized_wxyz")
    if q is None:
        # CBoard publishes raw IMU ZYX angles. Reconstruct the whole attitude
        # before changing basis. A missing roll cannot be assumed to be zero.
        pair_deg = pair(sample, "feedback_", "_deg")
        roll = sample.get("feedback_roll_deg")
        if pair_deg is None:
            return None
        if m == IDENTITY:
            return (*pair_deg, roll)
        if not number(roll):
            return None
        yaw, pitch, roll = (math.radians(v)*0.5 for v in (*pair_deg, roll))
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cr, sr = math.cos(roll), math.sin(roll)
        q = (cy*cp*cr + sy*sp*sr, cy*cp*sr - sy*sp*cr,
             cy*sp*cr + sy*cp*sr, sy*cp*cr - cy*sp*sr)
    if len(q) != 4 or not all(number(v) for v in q):
        return None
    w, u, v, t = q
    # For M in SO(3), conjugating R by M.T @ R @ M rotates only
    # the vector part of its quaternion by M.T. Never change raw samples.
    x = m[0]*u + m[3]*v + m[6]*t
    y = m[1]*u + m[4]*v + m[7]*t
    z = m[2]*u + m[5]*v + m[8]*t
    norm2 = w*w + x*x + y*y + z*z
    if not math.isfinite(norm2) or norm2 < 1e-12:
        return None
    sp = max(-1., min(1., 2*(w*y - x*z)/norm2))
    pitch = math.asin(sp)
    if abs(math.cos(pitch)) < 1e-7:
        # Same singularity convention as tools::eulers(R, 2, 1, 0).
        roll = 0.
        yaw = math.atan2(2*(w*z-x*y), norm2-2*(x*x+z*z))
    else:
        yaw = math.atan2(2*(w*z+x*y), norm2-2*(y*y+z*z))
        roll = math.atan2(2*(w*x+y*z), norm2-2*(x*x+y*y))
    return tuple(math.degrees(v) for v in (yaw, pitch, roll))


def wrap(angle):
    return (angle + 180) % 360 - 180


def pair(fields, prefix, suffix="", scale=1):
    values = [fields.get(prefix + ax + suffix) for ax in AXES]
    if all(number(v) for v in values):
        result = tuple(v * scale for v in values)
        if all(number(v) for v in result):
            return result
    return None


def put(row, key, values):
    for i, ax in enumerate(AXES):
        row[f"{key}_{ax}_deg"] = None if values is None else values[i]


def difference(a, b):
    if a is not None and b is not None:
        return wrap(a[0] - b[0]), a[1] - b[1]
    return None


def raw_payload(f, prefix):
    data = [f.get(f"{prefix}/data{i}") for i in range(8)]
    dlc = f.get(prefix + "/dlc")
    if not number(dlc) or not 0 <= dlc <= 8 or not float(dlc).is_integer():
        return None
    if all(number(v) and 0 <= v <= 255 and float(v).is_integer() for v in data[:int(dlc)]):
        return bytes(int(v) for v in data[:int(dlc)]).hex(" ").upper()
    return None


def derive_udp(item):
    """Decode one datagram. Plotter emits a separate datagram per nested object."""
    f = item.get("fields") or {}
    d = {}
    # Main's debug datagram and CommandGener's debug datagram use the same
    # vision/debug path but arrive separately. Parse this independently of
    # command_valid or it will be dropped with the other datagram.
    if "vision/debug/recording_active" in f:
        d["recording_active"] = f["vision/debug/recording_active"] in (1, True)
    if "vision/debug/command_valid" in f or "vision/debug/cmd_yaw_rad" in f:
        cmd = pair(f, "vision/debug/cmd_", "_rad")
        d["command_valid"] = f.get("vision/debug/command_valid") in (1, True) and cmd is not None
        if cmd:
            d["command_yaw_rad"], d["command_pitch_rad"] = cmd
            put(d, "command", tuple(map(math.degrees, cmd)))
        for key in ("pre_comp_yaw_rad", "pre_comp_pitch_rad", "yaw_offset_deg", "pitch_offset_deg"):
            value = f.get("vision/debug/" + key)
            if number(value):
                d[key] = value
        if number(f.get("vision/debug/horizon_distance_m")):
            d["command_horizon_distance_m"] = f["vision/debug/horizon_distance_m"]
        if "vision/debug/shoot_requested" in f:
            d["command_shoot"] = f["vision/debug/shoot_requested"] in (1, True)
        if "vision/debug/fixed_command" in f:
            d["fixed_command"] = f["vision/debug/fixed_command"] in (1, True)
        az = f.get("vision/debug/aim_azimuth_rad")
        line = f.get("vision/debug/aim_line_pitch_rad")
        if d["command_valid"] and number(az):
            d["azimuth_deg"] = math.degrees(az)
        if d["command_valid"] and number(line):
            d["line_pitch_up_deg"] = math.degrees(line)
    # The legacy duplicate lacks command_valid. It cannot override the debug packet.
    if "vision/cmd_yaw" in f:
        put(d, "legacy_unverified", pair(f, "vision/cmd_"))
    if "project/tx/valid" in f or "project/tx/yaw" in f:
        tx = pair(f, "project/tx/")
        d.update(tx_valid=f.get("project/tx/valid") in (1, True) and tx is not None,
                 tx_control=f.get("project/tx/control") in (1, True),
                 tx_shoot=f.get("project/tx/shoot") in (1, True),
                 tx_age_ms=f.get("project/tx/age_ms"), tx_hex=raw_payload(f, "project/tx"),
                 tx_id=f.get("project/tx/can_id"), tx_dlc=f.get("project/tx/dlc"))
        distance = f.get("project/tx/horizon_distance")
        if number(distance):
            d["tx_horizon_distance_m"] = distance
        if tx:
            d["tx_yaw_raw_rad"], d["tx_pitch_raw_rad"] = tx
            put(d, "tx", tuple(map(math.degrees, tx)))
    if "project/feedback/valid" in f or "project/feedback/yaw" in f:
        fb = pair(f, "project/feedback/")
        d["feedback_valid"] = f.get("project/feedback/valid") in (1, True) and fb is not None
        if fb and d["feedback_valid"]:
            put(d, "feedback", tuple(map(math.degrees, fb)))
            roll = f.get("project/feedback/roll")
            d["feedback_roll_deg"] = math.degrees(roll) if number(roll) else None
            speed = f.get("project/feedback/bullet_speed")
            if number(speed):
                d["feedback_bullet_speed_mps"] = speed
            for key in ("mode", "shoot_mode", "ft_angle"):
                value = f.get("project/feedback/" + key)
                if number(value):
                    d["feedback_" + key] = value
    # Main's frame-time YPR is already rotated. Do not apply the mount twice.
    gy = f.get("vision/gimbal_yaw", f.get("vision/debug/gimbal_yaw"))
    gp = f.get("vision/gimbal_pitch", f.get("vision/debug/gimbal_pitch"))
    if number(gy) and number(gp):
        d["gimbal_valid"] = True
        d["gimbal_yaw_deg"] = float(gy)
        d["gimbal_pitch_deg"] = float(gp)
    for ax in ("rx", "tx"):
        value = f.get("project/comm/" + ax + "_rate_hz")
        if number(value):
            d[f"reported_{ax}_hz"] = value
    if "project/comm/tx_enabled" in f:
        d["tx_enabled"] = f["project/comm/tx_enabled"] in (1, True)
    return d


def preview(cfg, offsets, fixed=None, command=None, tx=None):
    """Preview in command axes. Keep observation, inferred baseline and preview disjoint."""
    conf = cfg["yaw_offset_deg"], cfg["pitch_offset_deg"]
    delta = tuple((a - b) * sign * OFFSET_SCALE
                  for a, b, sign in zip(offsets, conf, (1, -1)))
    row = {"config_path": cfg["path"], "config_yaw_offset_deg": conf[0],
           "config_pitch_offset_deg": conf[1], "offline_yaw_offset_deg": offsets[0],
           "offline_pitch_offset_deg": offsets[1]}
    if fixed is not None:
        source = "fixed"
        base = fixed
        reference = (fixed[0] + conf[0] * OFFSET_SCALE, fixed[1] - conf[1] * OFFSET_SCALE)
    elif command is not None or tx is not None:
        source = "command" if command is not None else "tx"
        reference = command if command is not None else tx
        # This is an inference, never an observation of the production input.
        base = (reference[0] - conf[0] * OFFSET_SCALE, reference[1] + conf[1] * OFFSET_SCALE)
    else:
        source, base, reference = "waiting", None, None
    after = None if reference is None else (reference[0] + delta[0], reference[1] + delta[1])
    row.update(preview_source=source, baseline_inferred=source in ("command", "tx"))
    put(row, "baseline", base)
    put(row, "configured", reference)
    put(row, "preview", after)
    put(row, "delta", delta)
    for i, ax in enumerate(AXES):
        row[f"target_{ax}_raw_deg"] = None if fixed is None else fixed[i]
        row[f"target_{ax}_compensated_deg"] = None if after is None else after[i]
    return row


class Monitor:
    """Keep separate clocks for CAN, command, feedback and last host submission."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.feedback_mount = checked_mount(cfg.get("R_gimbal2imubody", IDENTITY))
        self.last = {}
        self.times = {"can": deque(maxlen=4000), "udp": deque(maxlen=4000)}
        self.counts = dict(invalid=0, flips=0, jumps=0, gaps=0)
        self.last_issue = ""
        self.expired = set()

    def reset_udp(self):
        """Forget the previous process's UDP state, preserving the independent CAN stream."""
        self.times["udp"].clear()
        self.expired.discard("udp")
        for name in ("command", "feedback", "tx", "gimbal", "legacy", "comm", "recording"):
            self.last.pop(name, None)

    def observe(self, item):
        src, now = item["source"], item["host_monotonic_ns"]
        d = {"host_monotonic_ns": now, "source": src}
        times = self.times[src]
        if times:
            gap = (now - times[-1]) / 1e6
            d[src + "_dt_ms"] = gap
            if gap < 0:
                self.issue("invalid", "时间戳逆序", d)
                return d
        times.append(now)
        self.expired.discard(src)
        if src == "can":
            for key in ("q_raw_wxyz", "norm_pre", "q_normalized_wxyz", "source_valid",
                        "feedback_yaw_deg", "feedback_pitch_deg", "feedback_roll_deg",
                        "data_hex", "can_id", "dlc", "invalid_reason"):
                d[key] = item.get(key)
            if not d["source_valid"]:
                self.issue("invalid", "无效四元数", d)
            elif "can" in self.last:
                old = self.last["can"]
                q0, q1 = old["q_normalized_wxyz"], d["q_normalized_wxyz"]
                if old["source_valid"] and q0 and q1 and d.get("can_dt_ms", 0) < 250:
                    dot = sum(a*b for a, b in zip(q0, q1))
                    angle = math.degrees(2*math.acos(min(1, abs(dot))))
                    d["rotation_change_deg"] = angle
                    if dot < -.999:
                        self.issue("flips", "q / −q 翻转", d)
                    elif angle > 45:
                        self.issue("jumps", "相邻姿态跳变 > 45°", d)
            self.last["can"] = d
        else:
            if item.get("parse_error"):
                self.issue("invalid", "UDP 格式错误", d)
            d.update(derive_udp(item))
            for key in ("command", "feedback", "tx", "gimbal"):
                if key + "_valid" in d:
                    self.last[key] = d
            if "recording_active" in d:
                self.last["recording"] = d
            if "tx_enabled" in d:
                self.last["comm"] = d
            if "legacy_unverified_yaw_deg" in d:
                self.last["legacy"] = d
        return d

    def issue(self, key, msg, row):
        self.counts[key] += 1
        self.last_issue = msg
        row["issue"] = msg

    def snapshot(self, now):
        row = {"host_monotonic_ns": now}
        for source, times in self.times.items():
            while len(times) > 2 and times[1] < now - NS:
                times.popleft()
            alive = times and now - times[-1] <= NS // 2
            if times and not alive and source not in self.expired:
                self.issue("gaps", source.upper() + " 中断", row)
                self.expired.add(source)
            recent = len(times) > 1 and times[-1] > times[0] and times[0] >= now - NS * 1.5
            row[source + "_hz"] = (len(times)-1)*NS/(times[-1]-times[0]) if alive and recent else None
            row[source + "_alive"] = bool(alive)
        def current(key, ttl):
            rec = self.last.get(key)
            if rec:
                age = (now - rec["host_monotonic_ns"]) / 1e6
                if 0 <= age <= ttl:
                    row[key + "_sample_ns"] = rec["host_monotonic_ns"]
                    return rec
            return {}
        if len(self.times["udp"]) >= 2 and row["udp_alive"]:
            row["udp_dt_ms"] = (self.times["udp"][-1] - self.times["udp"][-2])/1e6
        cmd = current("command", 250)
        legacy = current("legacy", 250)
        comm = current("comm", 350)
        tx = current("tx", 350)
        can = current("can", self.cfg.get("imu_timeout_ms", 100))
        fb = current("feedback", 250)
        gimbal = current("gimbal", 1200)
        rec = current("recording", 350)
        for key in ("reported_tx_hz", "reported_rx_hz"):
            row[key] = comm.get(key)
        row["command_valid"] = cmd.get("command_valid")
        if "recording_active" in rec:
            row["recording_active"] = rec.get("recording_active")
        elif "recording_active" in cmd:
            row["recording_active"] = cmd.get("recording_active")
        if row["command_valid"]:
            put(row, "command", pair(cmd, "command_", "_deg"))
            row["azimuth_deg"] = cmd.get("azimuth_deg")
            row["line_pitch_up_deg"] = cmd.get("line_pitch_up_deg")
            for key in ("pre_comp_yaw_rad", "pre_comp_pitch_rad"):
                if number(cmd.get(key)):
                    row[key.replace("_rad", "_deg")] = math.degrees(cmd[key])
        if cmd:
            for key in ("yaw_offset_deg", "pitch_offset_deg"):
                if number(cmd.get(key)):
                    row["applied_" + key] = cmd[key]
            for key in ("command_shoot", "command_horizon_distance_m"):
                if cmd.get(key) is not None:
                    row[key] = cmd[key]
            row["fixed_command"] = cmd.get("fixed_command")
        # Keep the reported frame-time attitude separate from the live green trace.
        row["gimbal_valid"] = bool(gimbal.get("gimbal_valid"))
        if row["gimbal_valid"]:
            row["gimbal_yaw_deg"] = gimbal.get("gimbal_yaw_deg")
            row["gimbal_pitch_deg"] = gimbal.get("gimbal_pitch_deg")
        if not cmd and legacy:
            put(row, "legacy_unverified", pair(legacy, "legacy_unverified_", "_deg"))
        age = tx.get("tx_age_ms")
        if number(age) and age >= 0:
            row["tx_age_ms"] = age + (now - tx["host_monotonic_ns"])/1e6
        row["tx_valid"] = tx.get("tx_valid")
        row["tx_control"] = tx.get("tx_control")
        row["tx_enabled"] = comm.get("tx_enabled")
        row["tx_fresh"] = bool(row["tx_valid"] and row.get("tx_age_ms", math.inf) <= 250)
        if row["tx_fresh"]:
            put(row, "tx", pair(tx, "tx_", "_deg"))
            for k in ("tx_id", "tx_dlc", "tx_hex", "tx_yaw_raw_rad", "tx_pitch_raw_rad",
                      "tx_shoot", "tx_horizon_distance_m"):
                row[k] = tx.get(k)
        row["tx_active"] = row["tx_fresh"] and bool(row["tx_control"]) and row["tx_enabled"] is not False
        if can:
            for key in ("data_hex", "can_id", "dlc", "q_raw_wxyz", "norm_pre", "can_dt_ms"):
                row[key] = can.get(key)
            if can.get("source_valid"):
                row["q_normalized_wxyz"] = can.get("q_normalized_wxyz")
        signal = can if can.get("source_valid") else fb if fb.get("feedback_valid") else {}
        # One conversion per screen update, after selecting a fresh CAN or UDP sample.
        axes = mounted_feedback(signal, self.feedback_mount)
        row["feedback_source"] = signal.get("source")
        row["feedback_valid"] = axes is not None
        row["feedback_incomplete"] = bool(signal) and axes is None
        if axes is not None:
            if self.cfg.get("feedback_profile") == "parameter3":
                # Match the debug publisher's rad-to-display conversion (57.3).
                axes = tuple(math.radians(v) * 57.3 if v is not None else None for v in axes)
            put(row, "feedback", axes[:2])
            row["feedback_roll_deg"] = axes[2]
            row["feedback_observed_ns"] = signal["host_monotonic_ns"]
        for key in ("feedback_bullet_speed_mps", "feedback_mode", "feedback_shoot_mode",
                    "feedback_ft_angle"):
            value = fb.get(key)
            if value is None:
                value = signal.get(key)
            if value is not None:
                row[key] = value
        if row["tx_active"] and axes is not None and row["tx_age_ms"] <= 100 and abs(
                signal["host_monotonic_ns"] - (now - row["tx_age_ms"]*1e6)) <= NS // 10:
            put(row, "tx_error", difference(pair(row, "tx_", "_deg"), pair(row, "feedback_", "_deg")))
        return row
