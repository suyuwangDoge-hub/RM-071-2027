"""T75 realtime upper/lower monitor with live compensation and fixed-command editing.

Only live telemetry is shown. There is no history/replay and no recording UI.
Edits send small JSON UDP datagrams to the local mt_auto_aim_debug process
(loopback only); they never write CAN or YAML.
"""
from __future__ import annotations

import json
import math
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QWidget, QMainWindow, QVBoxLayout, QHBoxLayout, QGridLayout, QFrame, QLabel,
    QDoubleSpinBox, QPushButton, QSizePolicy, QApplication, QCheckBox,
)

from telemetry import Monitor, number, pair
from widgets_pose import Trend

BLUE, GREEN, ORANGE = "#2159cc", "#00867e", "#da6900"
GRAY, VIOLET, RED = "#6a7e97", "#8953c1", "#c84263"

MODES = ("idle", "auto_aim", "small_buff", "big_buff", "outpost")
SHOOT_MODES = ("left_shoot", "right_shoot", "both_shoot")
CALIBRATION_KEYS = (
    "R_gimbal2imubody", "R_camera2gimbal", "t_camera2gimbal",
    "camera_matrix", "distort_coeffs",
)
TUNING_KEYS = (
    "exposure_ms", "gain", "min_confidence", "score_threshold",
    "nms_threshold", "use_traditional", "use_roi",
)
TRACKER_KEYS = (
    "ekf_p0_diag", "ekf_linear_accel_var", "ekf_angular_accel_var",
)
PRESET_KEYS = CALIBRATION_KEYS + ("yaw_offset", "pitch_offset") + TUNING_KEYS + TRACKER_KEYS
CALIBRATION_BEGIN = "# ---- CALIBRATION_PRESET_BEGIN ----"
CALIBRATION_END = "# ---- CALIBRATION_PRESET_END ----"


def normalize_fixed_geometry_preset(preset):
    """Copy a preset with numbered-robot r/l/h P0 pinned to zero.

    C2T75-2 uses fixed 4-armor geometry (r=0.2 m, l=h=0). A calibration
    preset must never write the last three P0 entries back to non-zero.
    """
    if not isinstance(preset, dict):
        return preset
    normalized = dict(preset)
    p0 = preset.get("ekf_p0_diag")
    if isinstance(p0, list) and len(p0) == 11:
        normalized["ekf_p0_diag"] = list(p0[:8]) + [0.0, 0.0, 0.0]
    return normalized


CSS = """
QMainWindow, QWidget#main {background:#eff4fa;}
QWidget {font-family:'Noto Sans CJK SC','Microsoft YaHei',sans-serif; font-size:12px; color:#213a57;}
QLabel#headline {font-size:16px;font-weight:700;color:#143450;}
QFrame#panel {border-radius:7px; background:white; border:1px solid #d7e2ef;}
QDoubleSpinBox {background:#fff; border:1px solid #ccd8e6;border-radius:5px; padding:4px 19px 4px 7px; min-height:20px;}
QPushButton {background:#fff; border:1px solid #ccd8e6;border-radius:5px; padding:4px 7px; min-height:20px;}
QPushButton:hover {border:1px solid #3475ca;}
QPushButton:checked {background:#d9e8fa;border:1px solid #3475ca;font-weight:600;}
"""


def label(text="", color=None):
    obj = QLabel(text)
    obj.setTextFormat(Qt.PlainText)
    if color:
        obj.setStyleSheet(f"color:{color};")
    return obj


def fit_label():
    obj = label()
    obj.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    obj.setTextInteractionFlags(Qt.TextSelectableByMouse)
    return obj


def fmt(x, n=2):
    return f"{x:+.{n}f}°" if number(x) else "—"


def angles(row, key):
    v = pair(row, key + "_", "_deg")
    return "— / —" if v is None else f"{fmt(v[0])}   /   {fmt(v[1])}"


def set_block_enabled_in_text(text, block_name, enabled):
    """Change one top-level block's enabled scalar, preserving YAML comments."""
    lines = text.splitlines(keepends=True)
    in_block = False
    block_indent = 0
    for index, line in enumerate(lines):
        stripped = line.lstrip(" \t")
        indent = len(line) - len(stripped)
        if not in_block and stripped.startswith(block_name + ":"):
            in_block = True
            block_indent = indent
            continue
        if in_block and stripped and not stripped.startswith("#") and indent <= block_indent:
            break
        if in_block and indent > block_indent and re.match(r"^\s+enabled\s*:", line):
            lines[index] = re.sub(
                r"(^\s+enabled\s*:\s*)(?:true|false)", r"\g<1>" + (
                    "true" if enabled else "false"), line, count=1)
            return "".join(lines)
    raise ValueError(f"config has no {block_name}.enabled field")


def set_fixed_enabled_in_text(text, enabled):
    """Change only the fixed_command.enabled scalar, preserving YAML comments."""
    return set_block_enabled_in_text(text, "fixed_command", enabled)


def set_precise_fire_enabled_in_text(text, enabled):
    """Change only the precise_fire.enabled scalar, preserving YAML comments."""
    return set_block_enabled_in_text(text, "precise_fire", enabled)


def calibration_block_text(preset):
    """Render one calibration preset into the marked block in standard4_T75.yaml."""
    preset = normalize_fixed_geometry_preset(preset)
    lines = [
        f"# 当前标定参数: {preset['label']} · {preset.get('caption', '')}",
        f"# 相机同理想情况的偏角: {preset.get('angle_note', '')}",
        f"# 重投影误差: {preset.get('reprojection_note', '')}",
    ]
    for key in CALIBRATION_KEYS:
        lines.append(f"{key}: " + json.dumps(list(preset[key]), ensure_ascii=False))
    return "\n".join(lines) + "\n"


def set_calibration_in_text(text, preset):
    """Replace the marked calibration block, offsets and tuning preset scalars."""
    preset = normalize_fixed_geometry_preset(preset)
    start = text.find(CALIBRATION_BEGIN)
    end = text.find(CALIBRATION_END, start + 1) if start >= 0 else -1
    if start < 0 or end < 0:
        raise ValueError("config has no CALIBRATION_PRESET block")
    start_next = text.find("\n", start)
    end_line = text.rfind("\n", 0, end) + 1
    if start_next < 0 or end_line <= start_next:
        raise ValueError("config has an invalid CALIBRATION_PRESET block")
    text = text[:start_next + 1] + calibration_block_text(preset) + text[end_line:]
    for key in ("yaw_offset", "pitch_offset") + TUNING_KEYS + TRACKER_KEYS:
        if key not in preset:
            continue
        pattern = re.compile(rf"(?m)^{key}\s*:.*$")
        text, count = pattern.subn(
            f"{key}: " + json.dumps(preset[key]), text, count=1)
        if count != 1:
            raise ValueError(f"config has no active {key} field")
    return text


def set_pnp_calibration_in_text(text, preset):
    """Update camera_matrix / distort / R_gimbal in configs/calibration.yaml only."""
    for key in ("R_gimbal2imubody", "camera_matrix", "distort_coeffs"):
        pattern = re.compile(rf"^(?P<key>{re.escape(key)}\s*:\s*).*$", re.M)
        new_text, count = pattern.subn(
            lambda match, k=key: match.group(1) + json.dumps(list(preset[k])),
            text, count=1)
        if count != 1:
            raise ValueError(f"calibration.yaml has no active {key} field")
        text = new_text
    text, count = re.subn(
        r"(?m)^# 重投影误差:.*$", "# 重投影误差: " + str(preset.get("reprojection_note", "")),
        text, count=1)
    if count != 1:
        raise ValueError("calibration.yaml has no 重投影误差 comment")
    return text


def load_calibration_presets(path):
    """Load the named presets; missing/invalid file just means no buttons."""
    try:
        import yaml
        raw = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    except Exception:
        return {}
    if not isinstance(raw, dict):
        return {}
    presets = {}
    for preset_id, preset in raw.items():
        if not isinstance(preset, dict) or not preset.get("label"):
            continue
        # 仅含部分标定字段的本地自定义预设也要保留；未包含的字段沿用当前值。
        if not all(isinstance(preset.get(key), list) for key in CALIBRATION_KEYS):
            continue
        presets[str(preset_id)] = normalize_fixed_geometry_preset(preset)
    return presets


def matching_calibration_id(config, presets):
    list_keys = CALIBRATION_KEYS + ("ekf_p0_diag",)
    for preset_id, preset in presets.items():
        match = True
        for key in PRESET_KEYS:
            if key not in preset:
                continue
            got, want = config.get(key), preset.get(key)
            if key in list_keys and (
                    not isinstance(got, list) or not isinstance(want, list)
                    or len(got) != len(want)):
                match = False
                break
            try:
                if key not in list_keys:
                    if not math.isclose(float(got), float(want),
                                        rel_tol=1e-9, abs_tol=1e-12):
                        match = False
                        break
                    continue
                if not all(math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-12)
                           for a, b in zip(got, want)):
                    match = False
                    break
            except (TypeError, ValueError):
                match = False
                break
        if match:
            return preset_id
    return None


class LiveTrend(Trend):
    """Trend with a continuously moving time axis for the live monitor."""

    def set_rows(self, rows):
        super().set_rows(rows)
        self.update()


class Workbench(QMainWindow):
    closed = pyqtSignal()

    def __init__(self, cfg, output_root=None, inbox=None, receivers=None):
        super().__init__()
        self.cfg = cfg
        # output_root is accepted for compatibility, but this live-only monitor
        # writes no history and never records.
        self.root = Path(output_root) if output_root else None
        self.inbox = inbox
        self.receivers = receivers or []
        self.monitor = Monitor(cfg)
        self.states = {}
        self.project_status = ""
        self.project_runs = set()
        self.project_ports = None  # None means not watching a specific process.
        self.project_since = 0
        self.filtered = 0
        self.active_row = {}
        self.started = time.monotonic_ns()
        self.offset_boxes = {}
        self.live_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.fixed_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        fixed = self.cfg.get("fixed_command") or {}
        self.fixed_values = {
            "enabled": bool(fixed.get("enabled", False)),
            "control": bool(fixed.get("control", True)),
            "shoot": bool(fixed.get("shoot", False)),
            "yaw_deg": float(fixed.get("yaw_deg", 0.0)),
            "pitch_deg": float(fixed.get("pitch_deg", 0.0)),
            "horizon_distance_m": float(fixed.get("horizon_distance_m", 0.0)),
        }
        precise = self.cfg.get("precise_fire") or {}
        self.precise_available = bool(precise.get("available", False))
        self.precise_enabled = bool(precise.get("enabled", False))
        self.fixed_port = int(self.cfg.get("fixed_command_port", 9872))
        preset_path = Path(self.cfg["path"]).with_name("calibration_presets.yaml")
        self.calibration_presets = load_calibration_presets(preset_path)
        try:
            import yaml
            active_config = yaml.safe_load(Path(self.cfg["path"]).read_text(encoding="utf-8"))
        except Exception:
            active_config = {}
        self.calibration_id = matching_calibration_id(active_config, self.calibration_presets)
        session_cfg = active_config.get("session_recording") if isinstance(active_config, dict) else {}
        if not isinstance(session_cfg, dict):
            session_cfg = {}
        session_output = Path(str(session_cfg.get("output_dir", "sessions")))
        if not session_output.is_absolute():
            session_output = Path(self.cfg["path"]).resolve().parent.parent / session_output
        self.session_root = session_output
        self.pnp_calibration = (
            active_config.get("pnp_calibration") if isinstance(active_config, dict) else None
        ) or "configs/calibration.yaml"
        self.record_available = bool(session_cfg.get("manual_start", False))
        self.recording_port = int(self.cfg.get("recording_control_port", 9874))
        self.record_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.record_state = "idle"
        self.record_session_dir = None
        self.record_zip_name = ""
        self._record_result = None
        self._record_request_time = 0.0
        self.record_package_thread = None
        self.parameter_buttons = {}
        self.trend_rows = deque(maxlen=650)
        self.switching = False
        self._switch_result = None
        self._child = None
        self._mode_thread = None
        self._sync_mode_buttons = True
        self._switch_label = ""
        self.build()
        for receiver in self.receivers:
            receiver.start()
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.tick()

    def build(self):
        self.setWindowTitle("071 · T75 实时监视")
        self.setStyleSheet(CSS)
        screen = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1260, screen.width() - 24), min(980, screen.height() - 54))
        central = QWidget()
        central.setObjectName("main")
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 9, 12, 8)
        root.setSpacing(7)

        head = QHBoxLayout()
        title = label("071   /   T75 实时姿态通信")
        title.setObjectName("headline")
        head.addWidget(title)
        self.mode = label("实时监视", GREEN)
        head.addWidget(self.mode)
        head.addStretch()
        if self.calibration_presets:
            head.addWidget(label("标定", GRAY))
            for preset_id, preset in self.calibration_presets.items():
                button = QPushButton(preset["label"])
                button.setCheckable(True)
                button.setToolTip(
                    f"{preset.get('caption', '')} · 偏角 {preset.get('angle_note', '')}"
                    f" · 重投影 {preset.get('reprojection_note', '')}")
                button.clicked.connect(
                    lambda *_, pid=preset_id: self.request_calibration(pid))
                head.addWidget(button)
                self.parameter_buttons[preset_id] = button
            self._refresh_calibration_buttons()
        head.addWidget(label("模式", GRAY))
        self.armor_mode_btn = QPushButton("瞄装甲板")
        self.armor_mode_btn.setCheckable(True)
        self.armor_mode_btn.clicked.connect(lambda *_: self.request_mode("armor"))
        head.addWidget(self.armor_mode_btn)
        self.center_mode_btn = QPushButton("瞄中心点")
        self.center_mode_btn.setCheckable(True)
        self.center_mode_btn.clicked.connect(lambda *_: self.request_mode("center"))
        self.center_mode_btn.setEnabled(self.precise_available)
        if not self.precise_available:
            self.center_mode_btn.setToolTip("当前配置没有 precise_fire.enabled，无法切换到瞄中心点")
        head.addWidget(self.center_mode_btn)
        self.fixed_mode_btn = QPushButton("固定值发送")
        self.fixed_mode_btn.setCheckable(True)
        self.fixed_mode_btn.clicked.connect(lambda *_: self.request_mode("fixed"))
        head.addWidget(self.fixed_mode_btn)
        self._refresh_mode_buttons()
        root.addLayout(head)
        self.status = fit_label()
        root.addWidget(self.status)
        self.switch_note = label("", GRAY)
        root.addWidget(self.switch_note)

        record_row = QHBoxLayout()
        self.record_btn = QPushButton("开始录制")
        self.record_btn.setEnabled(self.record_available)
        self.record_btn.setToolTip(
            "开始/结束 Session 录制（视频 + 参数）。结束后校验并导出 AutoTuning zip")
        self.record_btn.clicked.connect(self.toggle_recording)
        record_row.addWidget(self.record_btn)
        self.record_note = fit_label()
        self.record_note.setText(
            "未录制" if self.record_available
            else "录制按钮未启用（session_recording.manual_start=false）")
        record_row.addWidget(self.record_note, 1)
        root.addLayout(record_row)

        cards = QGridLayout()
        cards.setHorizontalSpacing(8)
        cards.setVerticalSpacing(8)
        root.addLayout(cards, 1)

        # --- upper -> lower: real TX snapshot and the currently generated command
        tx_card = QFrame()
        tx_card.setObjectName("panel")
        tx_lay = QVBoxLayout(tx_card)
        tx_lay.setContentsMargins(12, 8, 12, 10)
        tx_top = QHBoxLayout()
        tx_top.addWidget(label("上位机 → 下位机（发送的数据）", VIOLET))
        tx_top.addStretch()
        tx_top.addWidget(label("Yaw / Pitch", GRAY))
        tx_lay.addLayout(tx_top)
        self.tx_value = label("— / —", VIOLET)
        self.tx_value.setStyleSheet(f"color:{VIOLET};font-size:21px;font-weight:700;")
        tx_lay.addWidget(self.tx_value)
        self.tx_note = label()
        self.tx_note.setStyleSheet("color:#596f87;")
        tx_lay.addWidget(self.tx_note)
        self.gen_value = fit_label()
        tx_lay.addWidget(self.gen_value)
        cards.addWidget(tx_card, 0, 0)

        # --- lower -> upper: current feedback
        fb_card = QFrame()
        fb_card.setObjectName("panel")
        fb_lay = QVBoxLayout(fb_card)
        fb_lay.setContentsMargins(12, 8, 12, 10)
        fb_top = QHBoxLayout()
        fb_top.addWidget(label("当前下位机 → 上位机（反馈）", GREEN))
        fb_top.addStretch()
        fb_top.addWidget(label("Yaw / Pitch", GRAY))
        fb_lay.addLayout(fb_top)
        self.fb_value = label("没有下位机", GREEN)
        self.fb_value.setStyleSheet(f"color:{GREEN};font-size:21px;font-weight:700;")
        fb_lay.addWidget(self.fb_value)
        self.fb_note = label()
        self.fb_note.setStyleSheet("color:#596f87;")
        fb_lay.addWidget(self.fb_note)
        cards.addWidget(fb_card, 0, 1)

        # --- aim before compensation
        pre_card = QFrame()
        pre_card.setObjectName("panel")
        pre_lay = QVBoxLayout(pre_card)
        pre_lay.setContentsMargins(12, 8, 12, 10)
        pre_top = QHBoxLayout()
        pre_top.addWidget(label("没加补偿角前（瞄准角）", BLUE))
        pre_top.addStretch()
        pre_top.addWidget(label("Yaw / Pitch", GRAY))
        pre_lay.addLayout(pre_top)
        self.pre_value = label("— / —", BLUE)
        self.pre_value.setStyleSheet(f"color:{BLUE};font-size:21px;font-weight:700;")
        pre_lay.addWidget(self.pre_value)
        self.pre_note = label("等待有效目标", GRAY)
        pre_lay.addWidget(self.pre_note)
        cards.addWidget(pre_card, 1, 0)

        # --- editable compensation
        off_card = QFrame()
        off_card.setObjectName("panel")
        off_lay = QVBoxLayout(off_card)
        off_lay.setContentsMargins(12, 8, 12, 10)
        off_lay.setSpacing(4)
        off_top = QHBoxLayout()
        off_top.addWidget(label("补偿角 · 实时修改", ORANGE))
        off_top.addStretch()
        off_top.addWidget(label("直接作用于当前 mt_auto_aim_debug", GRAY))
        off_lay.addLayout(off_top)
        off_grid = QGridLayout()
        off_grid.setHorizontalSpacing(6)
        off_grid.setVerticalSpacing(3)
        for i, (key, name) in enumerate((("yaw", "Yaw 补偿"), ("pitch", "Pitch 补偿"))):
            box = QDoubleSpinBox()
            box.setDecimals(3)
            box.setRange(-360, 360)
            box.setSingleStep(0.1)
            box.setSuffix(" °")
            box.setKeyboardTracking(False)
            box.setValue(self.cfg[f"{key}_offset_deg"])
            box.setToolTip("修改后立刻发送到正在运行的 mt_auto_aim_debug；仅本次运行生效，不写回 YAML。")
            box.valueChanged.connect(self.offset_changed)
            self.offset_boxes[key] = box
            off_grid.addWidget(label(name, ORANGE), i, 0)
            off_grid.addWidget(box, i, 1)
        off_grid.setColumnStretch(1, 1)
        off_lay.addLayout(off_grid)
        self.applied_label = label("生效值：等待上位机回读", GRAY)
        off_lay.addWidget(self.applied_label)

        buttons = QHBoxLayout()
        self.restore_btn = QPushButton("恢复启动时 YAML")
        self.restore_btn.clicked.connect(self.restore)
        self.zero_btn = QPushButton("清零")
        self.zero_btn.clicked.connect(lambda: self.set_offsets(0, 0))
        buttons.addWidget(self.restore_btn)
        buttons.addWidget(self.zero_btn)
        buttons.addStretch()
        off_lay.addLayout(buttons)
        self.send_note = label("", GRAY)
        off_lay.addWidget(self.send_note)
        cards.addWidget(off_card, 1, 1)
        cards.setColumnStretch(0, 1)
        cards.setColumnStretch(1, 1)

        # --- fixed-value sender (no camera / no target)
        fixed_card = QFrame()
        fixed_card.setObjectName("panel")
        fixed_lay = QVBoxLayout(fixed_card)
        fixed_lay.setContentsMargins(12, 8, 12, 10)
        fixed_lay.setSpacing(4)
        fixed_top = QHBoxLayout()
        fixed_top.addWidget(label("固定值发送（无目标 / 无相机）", ORANGE))
        fixed_top.addStretch()
        self.fixed_state = label("固定值模式：未启用", GRAY)
        fixed_top.addWidget(self.fixed_state)
        fixed_lay.addLayout(fixed_top)
        fixed_fields = QHBoxLayout()
        fixed_fields.setSpacing(6)
        self.fixed_boxes = {}
        for key in ("control", "shoot"):
            box = QCheckBox(key)
            box.setChecked(self.fixed_values[key])
            self.fixed_boxes[key] = box
            fixed_fields.addWidget(box)
        for key, title, lo, hi, decimals, step, suffix in (
            ("yaw_deg", "Yaw", -180.0, 180.0, 3, 0.1, " °"),
            ("pitch_deg", "Pitch", -180.0, 180.0, 3, 0.1, " °"),
            ("horizon_distance_m", "距离", -3.2767, 3.2767, 3, 0.05, " m"),
        ):
            fixed_fields.addWidget(label(title))
            box = QDoubleSpinBox()
            box.setDecimals(decimals)
            box.setRange(lo, hi)
            box.setSingleStep(step)
            box.setSuffix(suffix)
            box.setKeyboardTracking(False)
            box.setValue(self.fixed_values[key])
            self.fixed_boxes[key] = box
            fixed_fields.addWidget(box)
        fixed_fields.addStretch()
        self.fixed_copy_btn = QPushButton("取当前生成值")
        self.fixed_copy_btn.clicked.connect(self.copy_current_command)
        fixed_fields.addWidget(self.fixed_copy_btn)
        fixed_lay.addLayout(fixed_fields)
        for box in self.fixed_boxes.values():
            if isinstance(box, QCheckBox):
                box.toggled.connect(self.fixed_changed)
            else:
                box.valueChanged.connect(self.fixed_changed)
        self.fixed_send_note = label(
            f"修改即发送到 127.0.0.1:{self.fixed_port}；仅对以 fixed_command.enabled=true 启动的 T75 生效。", GRAY)
        fixed_lay.addWidget(self.fixed_send_note)
        cards.addWidget(fixed_card, 2, 0, 1, 2)

        # --- live commanded / submitted / feedback angle curves (12 s window)
        chart_series = (
            ("cmd", "指令", BLUE),
            ("tx", "实际 TX", VIOLET),
            ("fb", "反馈", GREEN),
        )
        self.trend_yaw = LiveTrend("Yaw · 指令 / TX / 反馈", "°",
            [(f"{k}_yaw", text, color) for k, text, color in chart_series])
        self.trend_pitch = LiveTrend("Pitch · 指令 / TX / 反馈", "°",
            [(f"{k}_pitch", text, color) for k, text, color in chart_series])
        for chart in (self.trend_yaw, self.trend_pitch):
            chart.setMinimumHeight(155)
        cards.addWidget(self.trend_yaw, 3, 0)
        cards.addWidget(self.trend_pitch, 3, 1)
        cards.setRowStretch(3, 1)

        self.raw = fit_label()
        cards.addWidget(self.raw, 4, 0, 1, 2)
        self.footer = fit_label()
        root.addWidget(self.footer)

    # --- live values -----------------------------------------------------
    def tick(self):
        if self._record_result is not None:
            kind, detail = self._record_result
            self._record_result = None
            if kind == "ok":
                self.record_zip_name = str(detail)
                self._set_record_ui("idle", f"已打包：{detail}")
            else:
                self._set_record_ui("idle", f"打包失败：{detail}")
        if self._switch_result is not None:
            result = self._switch_result
            self._switch_result = None
            self.switching = False
            if result[0] == "error":
                self.switch_note.setText("切换失败：" + result[1])
                self._sync_mode_buttons = True
                self._refresh_calibration_buttons()
            else:
                label = self._switch_label or (
                    "固定值发送" if result[1] else ("瞄中心点" if self.precise_enabled else "瞄装甲板"))
                self.switch_note.setText(
                    f"已启动{label} T75（PID {result[2]}），等待监视服务刷新…")
            self._switch_label = ""
        if self._child is not None:
            self._child.poll()

        for item in self.inbox.drain():
            src = item.get("source", "")
            if src.endswith("_status"):
                name = "CAN" if src == "can_status" else "UDP " + str(item.get("port", ""))
                if item["status"] != "stopped":
                    self.states[name] = item.get("error") or "已监听"
                continue
            if src not in ("can", "udp"):
                continue
            if src == "udp" and self.project_ports is not None:
                peer = item.get("peer") or ()
                if (item["host_monotonic_ns"] < self.project_since or len(peer) < 2
                        or peer[0] != "127.0.0.1" or peer[1] not in self.project_ports):
                    self.filtered += 1
                    continue
            self.monitor.observe(item)

        now = time.monotonic_ns()
        r = self.monitor.snapshot(now)
        r.update(t_s=(now - self.started) / 1e9, source="workbench",
                 queue_drops=self.inbox.dropped)
        self.active_row = r
        self.show_row(r)
        self._update_recording_state(r)
        sample = {"t_s": r.get("t_s")}
        for source, prefix in (
            ("cmd", "command"), ("tx", "tx"), ("fb", "feedback"),
        ):
            for axis in ("yaw", "pitch"):
                value = r.get(f"{prefix}_{axis}_deg")
                if number(value):
                    sample[f"{source}_{axis}"] = value
        self.trend_rows.append(sample)
        rows = list(self.trend_rows)
        self.trend_yaw.set_rows(rows)
        self.trend_pitch.set_rows(rows)

    # --- Session recording (video + parameters -> AutoTuning zip) ---------
    def _set_record_ui(self, state, note=None):
        self.record_state = state
        texts = {
            "idle": ("开始录制", self.record_available),
            "starting": ("开始录制", False),
            "recording": ("结束录制", True),
            "stopping": ("结束录制", False),
            "packaging": ("打包中…", False),
        }
        text, enabled = texts.get(state, ("开始录制", False))
        self.record_btn.setText(text)
        self.record_btn.setEnabled(enabled)
        if note is not None:
            self.record_note.setText(note)

    def _latest_session_dir(self):
        try:
            candidates = [
                path for path in self.session_root.iterdir()
                if path.is_dir() and (path / "session_info.json").is_file()
            ]
        except OSError:
            return None
        if not candidates:
            return None
        return max(candidates, key=lambda path: path.stat().st_mtime_ns)

    def toggle_recording(self):
        if not self.record_available or self.record_state not in ("idle", "recording"):
            return
        if self.record_state == "idle":
            if self.switching:
                self.record_note.setText("切换进行中，稍后再开始录制")
                return
            if self.active_row.get("fixed_command"):
                self.record_note.setText("固定值发送模式不录制，请先切到瞄装甲板或瞄中心点")
                return
            if len(self.project_runs) != 1:
                self.record_note.setText("需要且只能有一个 T75 实例才能开始录制")
                return
            action, state, note = "start", "starting", "正在开始录制…"
        else:
            action, state, note = "stop", "stopping", "正在结束录制，等待校验打包…"
        try:
            self.record_socket.sendto(
                json.dumps({"action": action}).encode("utf-8"),
                ("127.0.0.1", self.recording_port))
        except OSError as exc:
            self.record_note.setText(f"录制控制发送失败：{exc}")
            return
        self._record_request_time = time.monotonic()
        self._set_record_ui(state, note)

    def _update_recording_state(self, row):
        active = row.get("recording_active")
        if self.record_state == "idle":
            if active is True:
                self.record_session_dir = self._latest_session_dir() or self.record_session_dir
                name = self.record_session_dir.name if self.record_session_dir else "已开始"
                self._set_record_ui("recording", f"录制中：{name} · 视频 + 参数")
            return
        if self.record_state == "starting":
            if active is True:
                self.record_session_dir = self._latest_session_dir() or self.record_session_dir
                name = self.record_session_dir.name if self.record_session_dir else "已开始"
                self._set_record_ui("recording", f"录制中：{name} · 视频 + 参数")
            elif active is not True and time.monotonic() - self._record_request_time > 2.5:
                self._set_record_ui("idle", "开始录制失败：没有收到录制状态，请查看 T75 日志")
            return
        if self.record_state == "recording":
            if active is False:
                self._set_record_ui("idle", "录制已停止：T75 侧已经结束（未打包）")
            return
        if self.record_state == "stopping":
            if active is False:
                self._set_record_ui("packaging", "结束录制：正在校验并打包…")
                self._package_recorded_session()
            elif active is not True and time.monotonic() - self._record_request_time > 60:
                self._set_record_ui("idle", "结束录制超时：没有收到录制结束确认")

    def _package_recorded_session(self):
        if self.record_package_thread is not None and self.record_package_thread.is_alive():
            return
        session_dir = self.record_session_dir
        if session_dir is None or not Path(session_dir).is_dir():
            session_dir = self._latest_session_dir()
            self.record_session_dir = session_dir
        if session_dir is None:
            self._record_result = ("error", "找不到本次 Session 目录")
            return
        self.record_package_thread = threading.Thread(
            target=self._package_worker, args=(Path(session_dir),), daemon=True)
        self.record_package_thread.start()

    def _package_worker(self, session_dir):
        root = Path(self.cfg["path"]).resolve().parent.parent
        try:
            checked = subprocess.run(
                [sys.executable, "tools/check_session.py", str(session_dir)],
                cwd=str(root), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=300)
            if checked.returncode != 0:
                tail = (checked.stdout or "").strip().splitlines()[-2:]
                self._record_result = ("error", "check_session 失败: " + " | ".join(tail))
                return
            packaged = subprocess.run(
                [sys.executable, "tools/session_to_package.py", "--session", str(session_dir),
                 "--cal", str(self.pnp_calibration), "--out", "auto_runs"],
                cwd=str(root), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=600)
            if packaged.returncode != 0:
                tail = (packaged.stdout or "").strip().splitlines()[-2:]
                self._record_result = ("error", "session_to_package 失败: " + " | ".join(tail))
                return
            zip_line = next(
                (line for line in (packaged.stdout or "").splitlines()
                 if line.startswith("zip:")), "")
            zip_path = Path(zip_line.split("zip:", 1)[1].strip()) if zip_line else None
            if zip_path is not None and not zip_path.is_absolute():
                zip_path = root / zip_path
            if zip_path is None or not zip_path.is_file():
                self._record_result = ("error", "打包完成但没有找到 zip")
                return
            self._record_result = ("ok", zip_path.name)
        except Exception as exc:
            self._record_result = ("error", str(exc))

    def project_changed(self, runs, opened):
        self.project_runs = set(runs)
        self._sync_mode_buttons = True
        self._refresh_mode_buttons()
        self._refresh_calibration_buttons()
        self.project_ports = set()
        self.project_since = time.monotonic_ns()
        self.filtered = 0
        self.monitor.reset_udp()
        self.active_row = {}
        if len(runs) > 1:
            self.project_status = "多个 T75 实例 · UDP 来源无法区分"
        elif runs:
            item = next(iter(runs))
            self.project_status = f"T75 PID {item.pid} · {item.mode}"
            if item.mode in ("视频回放", "仅识别"):
                self.project_status += " · 当前没有上发送数据"
        else:
            self.project_status = "T75 已退出 · 等待下次启动"
            if self.record_state == "recording":
                self._set_record_ui("idle", "录制中断：T75 已退出")
        print(self.project_status, flush=True)
        if opened:
            if self.isMinimized():
                self.showNormal()
            else:
                self.show()
            self.raise_()
            self.activateWindow()
        self.tick()

    # --- live compensation edit -----------------------------------------
    def offset_changed(self, *_):
        self.send_offsets(self.offset_boxes["yaw"].value(), self.offset_boxes["pitch"].value())

    def set_offsets(self, yaw, pitch):
        for key, value in (("yaw", yaw), ("pitch", pitch)):
            box = self.offset_boxes[key]
            box.blockSignals(True)
            box.setValue(float(value))
            box.blockSignals(False)
        self.send_offsets(yaw, pitch)

    def restore(self):
        self.set_offsets(self.cfg["yaw_offset_deg"], self.cfg["pitch_offset_deg"])

    def fixed_payload(self):
        return {
            "control": bool(self.fixed_boxes["control"].isChecked()),
            "shoot": bool(self.fixed_boxes["shoot"].isChecked()),
            "yaw_deg": round(float(self.fixed_boxes["yaw_deg"].value()), 3),
            "pitch_deg": round(float(self.fixed_boxes["pitch_deg"].value()), 3),
            "horizon_distance_m": round(
                float(self.fixed_boxes["horizon_distance_m"].value()), 3),
        }

    def fixed_changed(self, *_):
        payload = self.fixed_payload()
        try:
            self.fixed_socket.sendto(
                json.dumps(payload).encode("utf-8"), ("127.0.0.1", self.fixed_port))
            self.fixed_send_note.setText(
                f"已发送固定值 → 127.0.0.1:{self.fixed_port}   "
                f"control {int(payload['control'])} · shoot {int(payload['shoot'])} · "
                f"Yaw {payload['yaw_deg']:+.3f}° · Pitch {payload['pitch_deg']:+.3f}° · "
                f"距离 {payload['horizon_distance_m']:.3f} m")
        except OSError as exc:
            self.fixed_send_note.setText(f"固定值发送失败：{exc}")

    def copy_current_command(self):
        """Load the latest generated command into the fixed-value fields."""
        r = self.active_row
        if not r.get("command_valid"):
            self.fixed_send_note.setText("当前没有有效生成命令可复制")
            return
        values = {
            "control": bool(r.get("command_valid")),
            "shoot": bool(r.get("command_shoot") or False),
            "yaw_deg": float(r.get("command_yaw_deg", 0.0)),
            "pitch_deg": float(r.get("command_pitch_deg", 0.0)),
            "horizon_distance_m": float(r.get("command_horizon_distance_m") or 0.0),
        }
        for key, value in values.items():
            box = self.fixed_boxes[key]
            box.blockSignals(True)
            if isinstance(box, QCheckBox):
                box.setChecked(value)
            else:
                box.setValue(value)
            box.blockSignals(False)
        self.fixed_changed()

    @staticmethod
    def _pid_alive(pid):
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        return True

    def _switch_allowed(self):
        if self.record_state != "idle":
            self.switch_note.setText("录制进行中，请先结束录制")
            return False
        if self.switching:
            self.switch_note.setText("切换进行中，请等待旧进程退出…")
            return False
        child_running = self._child is not None and self._child.poll() is None
        watcher_saw_child = child_running and any(
            run.pid == self._child.pid for run in self.project_runs)
        if child_running and not watcher_saw_child:
            self.switch_note.setText("T75 正在运行，请稍候让监视服务识别新进程")
            return False
        if len(self.project_runs) > 1:
            self.switch_note.setText("检测到多个 T75 实例，无法自动切换；请先停掉多余实例")
            return False
        return True

    def _start_switch(self, fixed, label):
        pids = [run.pid for run in self.project_runs if self._pid_alive(run.pid)]
        self.switching = True
        self._sync_mode_buttons = False
        self._switch_result = None
        self._switch_label = label
        self.switch_note.setText(f"正在切换到{label}…（先停当前 T75，再重新启动）")
        self._mode_thread = threading.Thread(
            target=self._switch_worker, args=(bool(fixed), pids), daemon=True)
        self._mode_thread.start()

    def _refresh_mode_buttons(self):
        fixed = bool(self.fixed_values["enabled"])
        self.fixed_mode_btn.setChecked(fixed)
        self.armor_mode_btn.setChecked(not fixed and not self.precise_enabled)
        self.center_mode_btn.setChecked(not fixed and self.precise_enabled)

    def _refresh_calibration_buttons(self):
        for preset_id, button in self.parameter_buttons.items():
            button.setChecked(preset_id == self.calibration_id)

    def request_mode(self, mode):
        """Switch 瞄装甲板 / 瞄中心点 / 固定值发送 from the monitor buttons."""
        if mode not in ("armor", "center", "fixed"):
            raise ValueError(f"unknown workbench mode: {mode}")
        if mode == "center" and not self.precise_available:
            self.switch_note.setText("当前配置没有 precise_fire.enabled，无法切换到瞄中心点")
            self._refresh_mode_buttons()
            return
        if not self._switch_allowed():
            self._refresh_mode_buttons()
            return
        fixed = mode == "fixed"
        center = mode == "center"
        label = {"armor": "瞄装甲板", "center": "瞄中心点", "fixed": "固定值发送"}[mode]
        path = Path(self.cfg["path"])
        try:
            text = path.read_text(encoding="utf-8")
            new_text = set_fixed_enabled_in_text(text, bool(fixed))
            if not fixed and self.precise_available:
                new_text = set_precise_fire_enabled_in_text(new_text, center)
            if new_text != text:
                path.write_text(new_text, encoding="utf-8")
        except (OSError, ValueError) as exc:
            self.switch_note.setText(f"修改配置失败：{exc}")
            return

        self.fixed_values["enabled"] = bool(fixed)
        if not fixed and self.precise_available:
            self.precise_enabled = center
        self._refresh_mode_buttons()
        self._start_switch(bool(fixed), label)

    def request_calibration(self, parameter_id):
        """Switch a named calibration+tuning preset and restart T75."""
        self._refresh_calibration_buttons()
        if parameter_id == self.calibration_id:
            return
        preset = self.calibration_presets.get(parameter_id)
        if preset is None:
            self.switch_note.setText(f"找不到标定参数 {parameter_id}")
            return
        if not self._switch_allowed():
            return
        path = Path(self.cfg["path"])
        pnp_path = path.with_name("calibration.yaml")
        try:
            text = path.read_text(encoding="utf-8")
            new_text = set_calibration_in_text(text, preset)
            pnp_text = pnp_path.read_text(encoding="utf-8")
            new_pnp_text = set_pnp_calibration_in_text(pnp_text, preset)
            if new_text != text:
                path.write_text(new_text, encoding="utf-8")
            if new_pnp_text != pnp_text:
                pnp_path.write_text(new_pnp_text, encoding="utf-8")
        except (OSError, ValueError, KeyError) as exc:
            self._refresh_calibration_buttons()
            self.switch_note.setText(f"修改标定参数失败:{exc}")
            return
        self.calibration_id = parameter_id
        self.cfg["yaw_offset_deg"] = float(
            preset.get("yaw_offset", self.cfg["yaw_offset_deg"]))
        self.cfg["pitch_offset_deg"] = float(
            preset.get("pitch_offset", self.cfg["pitch_offset_deg"]))
        self._refresh_calibration_buttons()
        self._start_switch(
            bool(self.fixed_values["enabled"]), "标定" + str(preset["label"]))

    def _switch_worker(self, fixed, pids):
        try:
            for pid in pids:
                try:
                    os.kill(pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline and any(self._pid_alive(pid) for pid in pids):
                time.sleep(0.1)
            if any(self._pid_alive(pid) for pid in pids):
                self._switch_result = ("error", "旧 T75 在 30 秒内没有退出")
                return

            root = Path(self.cfg["path"]).resolve().parent.parent
            executable = root / "build" / "mt_auto_aim_debug"
            if not executable.is_file():
                self._switch_result = ("error", f"找不到 {executable}")
                return
            args = [str(executable)]
            if not fixed:
                try:
                    import yaml
                    config = yaml.safe_load(Path(self.cfg["path"]).read_text(encoding="utf-8"))
                    if config.get("communication_enabled") is False:
                        args.append("--disable-dt-gap-reset")
                except Exception:
                    pass
            self._child = subprocess.Popen(
                args, cwd=str(root), stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True)
            self._switch_result = ("started", bool(fixed), self._child.pid)
        except Exception as exc:
            self._switch_result = ("error", str(exc))

    def send_offsets(self, yaw, pitch):
        payload = json.dumps({"yaw_offset_deg": round(float(yaw), 3),
                              "pitch_offset_deg": round(float(pitch), 3)}).encode("utf-8")
        try:
            self.live_socket.sendto(payload, ("127.0.0.1", int(self.cfg.get("live_offset_port", 9871))))
            self.send_note.setText(
                f"已发送 → 127.0.0.1:{self.cfg.get('live_offset_port', 9871)}  "
                f"Yaw {yaw:+.3f}° / Pitch {pitch:+.3f}°（仅当前运行）")
        except OSError as exc:
            self.send_note.setText(f"发送失败：{exc}")

    # --- paint -----------------------------------------------------------
    def show_row(self, r):
        # Actual TX snapshot: these are the bytes/targets last submitted by CBoard.
        tx = pair(r, "tx_", "_deg")
        if r.get("tx_fresh") and tx is not None:
            self.tx_value.setText(angles(r, "tx"))
            bits = [("已提交" if r.get("tx_active") else "非控制帧")]
            bits.append(f"control {int(bool(r.get('tx_control')))}")
            if r.get("tx_shoot") is not None:
                bits.append(f"shoot {int(bool(r.get('tx_shoot')))}")
            if number(r.get("tx_horizon_distance_m")):
                bits.append(f"距离 {r['tx_horizon_distance_m']:.3f} m")
            bits.append(f"age {r['tx_age_ms']:.0f} ms")
            self.tx_note.setText("TX 快照 · " + " · ".join(bits))
        elif r.get("command_valid"):
            # No lower board / no submitted TX: still show the calculated upper-side
            # command prominently instead of leaving the main value blank.
            self.tx_value.setText(angles(r, "command"))
            if r.get("tx_enabled") is False:
                self.tx_note.setText("通信关闭 · 这是上位机计算结果（未发送）")
            else:
                self.tx_note.setText("没有实际 TX 快照 · 这是上位机计算结果（未发送）")
        else:
            self.tx_value.setText("— / —")
            if r.get("tx_enabled") is False:
                self.tx_note.setText("上位机未启用发送 · 没有实际 TX 快照")
            else:
                self.tx_note.setText("没有实际 TX 快照（等待有效目标和上位机计算）")

        # Command generated by the upper computer (command.control is the valid bit).
        if r.get("command_valid"):
            cmd = pair(r, "command_", "_deg")
            ctrl = "1"
            shoot = "—"
            if r.get("command_shoot") is not None:
                shoot = str(int(bool(r["command_shoot"])))
            hd = r.get("command_horizon_distance_m")
            self.gen_value.setText(
                "当前生成（含补偿）：" + angles(r, "command") +
                f"    control {ctrl} · shoot {shoot}" +
                (f" · 距离 {hd:.2f} m" if number(hd) else ""))
        elif r.get("command_valid") is False:
            self.gen_value.setText("当前生成：已收到上位机数据，但没有有效目标")
        else:
            self.gen_value.setText("当前生成：等待上位机遥测")

        # Lower board feedback (also works when direct CAN receiver is unavailable).
        if r.get("feedback_valid"):
            self.fb_value.setText(angles(r, "feedback"))
            bits = []
            if number(r.get("feedback_roll_deg")):
                bits.append(f"Roll {fmt(r['feedback_roll_deg'])}")
            if number(r.get("feedback_bullet_speed_mps")):
                bits.append(f"弹速 {r['feedback_bullet_speed_mps']:.2f} m/s")
            mode = r.get("feedback_mode")
            if number(mode) and 0 <= int(mode) < len(MODES):
                bits.append("mode " + MODES[int(mode)])
            shoot_mode = r.get("feedback_shoot_mode")
            if number(shoot_mode) and 0 <= int(shoot_mode) < len(SHOOT_MODES):
                bits.append(SHOOT_MODES[int(shoot_mode)])
            self.fb_note.setText(" · ".join(bits) if bits else "收到有效下位机反馈")
        else:
            self.fb_value.setText("没有下位机")
            self.fb_note.setText("未收到有效下位机反馈；上位机数据仍照常显示")

        # Angles before the yaw/pitch compensation was added.
        if r.get("command_valid") and number(r.get("pre_comp_yaw_deg")):
            self.pre_value.setText(
                f"{fmt(r['pre_comp_yaw_deg'])}   /   {fmt(r['pre_comp_pitch_deg'])}")
            self.pre_note.setText("Aimer 加补偿前的命令瞄准角（已含弹道解算，未加 yaw_offset / pitch_offset）")
        else:
            self.pre_value.setText("— / —")
            self.pre_note.setText("等待有效目标")

        # Readback of the compensation actually applied inside mt_auto_aim_debug.
        if number(r.get("applied_yaw_offset_deg")) and number(r.get("applied_pitch_offset_deg")):
            yaw, pitch = r["applied_yaw_offset_deg"], r["applied_pitch_offset_deg"]
            self.applied_label.setText(f"生效值：Yaw {yaw:+.3f}°   Pitch {pitch:+.3f}°")
            for key, value in (("yaw", yaw), ("pitch", pitch)):
                box = self.offset_boxes[key]
                if not box.hasFocus() and abs(box.value() - value) > 0.0005:
                    box.blockSignals(True)
                    box.setValue(value)
                    box.blockSignals(False)
        else:
            self.applied_label.setText(
                f"生效值：等待回读（YAML 启动值 {self.cfg['yaw_offset_deg']:+.3f}° / "
                f"{self.cfg['pitch_offset_deg']:+.3f}°）")

        # Link and process status (kept as live, not a log/history panel).
        up = "已收到" if r.get("udp_alive") else "未收到"
        lower = "有效" if r.get("feedback_valid") else "没有下位机"
        if r.get("fixed_command"):
            self.fixed_state.setText("固定值模式：已连接 · 编辑立即生效")
            self.fixed_state.setStyleSheet(f"color:{GREEN};")
        elif r.get("command_valid") is not None:
            self.fixed_state.setText("固定值模式：未启用")
            self.fixed_state.setStyleSheet(f"color:{GRAY};")
        elif self.fixed_values.get("enabled"):
            self.fixed_state.setText("固定值模式：等待 T75 遥测")
            self.fixed_state.setStyleSheet(f"color:{ORANGE};")
        else:
            self.fixed_state.setText("固定值模式：未启用")
            self.fixed_state.setStyleSheet(f"color:{GRAY};")
        if self._sync_mode_buttons and not self.switching and self.active_row:
            fixed_active = self.active_row.get("fixed_command")
            if fixed_active is not None:
                self.fixed_mode_btn.setChecked(bool(fixed_active))
                if fixed_active:
                    self.armor_mode_btn.setChecked(False)
                    self.center_mode_btn.setChecked(False)
                else:
                    self.armor_mode_btn.setChecked(not self.precise_enabled)
                    self.center_mode_btn.setChecked(self.precise_enabled)
        error = " · ".join(f"{k}: {v}" for k, v in self.states.items() if v != "已监听")
        status = (f"[{self.project_status or '未检测进程'}]   上位机遥测 {up} · 下位机反馈 {lower}"
                  f" · UDP {self.cfg.get('telemetry_port', 9870)}")
        if self.filtered:
            status += f" · 已忽略 {self.filtered} 包未匹配遥测"
        if error:
            status += " · " + error
        if self.project_ports is not None and not self.project_ports and self.project_runs:
            status += " · 未识别到 T75 发布端口"
        self.status.setText(status)
        self.mode.setText(self.project_status or "实时监视")

        # Raw frame bytes are useful to verify what actually went on the wire.
        def frame(name, id_key, dlc_key, hex_key):
            ident = r.get(id_key)
            if not number(ident):
                return name + " —"
            return f"{name} 0x{int(ident):03X} [{int(r.get(dlc_key) or 0)}] {r.get(hex_key) or '—'}"
        q = r.get("q_raw_wxyz")
        qline = " ".join(f"{v:+.4f}" for v in q) if q else "—"
        self.raw.setText("    |    ".join((
            frame("TX", "tx_id", "tx_dlc", "tx_hex"),
            frame("CAN", "can_id", "dlc", "data_hex"),
            "q(wxyz) " + qline)))

        self.footer.setText(
            "实时数据 · 无历史回放 · 全部单位 °  ·  Yaw 左正 / Pitch 低头正 / Roll 右手定则  ·  "
            f"补偿修改只改当前运行，不写回 YAML  ·  队列丢弃 {self.inbox.dropped}  ·  "
            f"无效 {self.monitor.counts['invalid']} 跳变 {self.monitor.counts['jumps']}")

    def closeEvent(self, event):
        self.timer.stop()
        for receiver in self.receivers:
            receiver.stop()
        for receiver in self.receivers:
            receiver.join(1)
        self.tick()
        try:
            self.live_socket.close()
        except OSError:
            pass
        try:
            self.fixed_socket.close()
        except OSError:
            pass
        try:
            self.record_socket.close()
        except OSError:
            pass
        self.closed.emit()
        event.accept()
        self.deleteLater()
