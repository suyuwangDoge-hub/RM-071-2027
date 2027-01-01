#!/usr/bin/env python3
"""AX650 CAN feedback display. Single read-only observer, no log or control path."""
import os
from pathlib import Path
import socket
import struct
import sys
import time
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'configs' / 'standard4_T75.yaml'
# The AX650 uses Linux aarch64 with 64-bit timespec. Python 3.10 omits SO_TIMESTAMPNS.
STAMP = getattr(socket, 'SO_TIMESTAMPNS', 35)
TIMESPEC = struct.Struct('=qq')
FILTER = struct.Struct('=II')
HEADER = struct.Struct('=IB3x')
TIMEOUT = 500_000_000  # Display only. No data older than 500 ms is shown.
INTERVAL_MS = 50
IGNORE = socket.MSG_CTRUNC | socket.MSG_TRUNC | socket.MSG_DONTROUTE | socket.MSG_CONFIRM

def config():
    data = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    chan, ident = data['can_interface'], data['bullet_speed_canid']
    if isinstance(ident, str):
        ident = int(ident, 0)
    if not isinstance(chan, str) or not chan or len(os.fsencode(chan)) >= 16 or '\0' in chan:
        raise ValueError("无效接口名")
    if type(ident) is not int or not 0 <= ident <= 0x7ff:
        raise ValueError("无效反馈标识")
    return chan, ident

def open_receiver(chan, ident):
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        # Standard data frames only. Local echo is also excluded on receipt.
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                     FILTER.pack(ident, 0xC00007FF))
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
        s.setsockopt(socket.SOL_SOCKET, STAMP, 1)
        s.setblocking(False)
        s.bind((chan,))
        return s
    except Exception:
        s.close()
        raise

def decode(ident, data, aux, flags):
    if len(data) != 16 or flags & IGNORE or HEADER.unpack_from(data) != (ident, 6):
        return None
    value = struct.unpack_from('>h', data, 8)[0]
    if value < 0 or data[10] >= 5 or data[11] >= 3:
        return None
    for level, kind, buf in aux:
        if level == socket.SOL_SOCKET and kind == STAMP and len(buf) >= TIMESPEC.size:
            sec, ns = TIMESPEC.unpack_from(buf)
            if 0 <= ns < 1_000_000_000:
                return value / 100.0, sec * 1_000_000_000 + ns
    return None

def display(last, chan, current):
    if last is None:
        return '等待反馈', None, '—', None
    speed, when = last
    delay = current - when
    if delay < 0 or delay >= TIMEOUT:
        return '反馈超时', None, '—', None
    sec, ns = divmod(when, 1_000_000_000)
    clock = time.strftime('%H:%M:%S', time.gmtime(sec + 8 * 3600)) + f'.{ns // 1_000_000:03d}'
    return chan + ' 接收中', speed, clock, delay // 1_000_000

class Reader:
    def __init__(self):
        self.rx, self.last = None, None
        self.retry = 0
        self.status = '等待接口'
        self.chan, self.ident = '', None

    def close(self):
        if self.rx is not None:
            self.rx.close()
        self.rx = self.last = None

    def read(self):
        if self.rx is None:
            if time.monotonic() < self.retry:
                return self.status, None, '—', None
            self.retry = time.monotonic() + 1
            try:
                self.chan, self.ident = config()
            except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
                self.status = '配置异常'
                return self.status, None, '—', None
            try:
                self.rx = open_receiver(self.chan, self.ident)
            except OSError:
                self.status = '接口不可用'
                return self.status, None, '—', None
        try:
            # Drain one bounded batch. Render only the latest valid observation.
            for _ in range(256):
                try:
                    frame, ctl, flags, _src = self.rx.recvmsg(16, socket.CMSG_SPACE(TIMESPEC.size))
                except BlockingIOError:
                    break
                if flags & (socket.MSG_DONTROUTE | socket.MSG_CONFIRM):
                    continue
                self.last = decode(self.ident, frame, ctl, flags)
            else:
                self.last = None
                return '接收积压', None, '—', None
        except OSError:
            self.close()
            self.status = '接口已断开'
            self.retry = time.monotonic() + 1
            return self.status, None, '—', None
        return display(self.last, self.chan, time.time_ns())

def main():
    from PyQt5 import QtCore, QtGui, QtWidgets
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("FeedbackCAN")
    app.setFont(QtGui.QFont("WenQuanYi Micro Hei", 10))
    w = QtWidgets.QWidget(None, QtCore.Qt.Window | QtCore.Qt.WindowStaysOnTopHint
                          | QtCore.Qt.WindowCloseButtonHint | QtCore.Qt.WindowMinimizeButtonHint)
    w.setWindowTitle("下位机弹速 · CAN 只读")
    w.setStyleSheet("QWidget {color: #192e49; background: #f8fafc;} QLabel {background: transparent;}")
    w.setAttribute(QtCore.Qt.WA_ShowWithoutActivating)
    box = QtWidgets.QVBoxLayout(w)
    box.setContentsMargins(20, 15, 20, 15)
    box.setSpacing(7)
    def label(text, style):
        widget = QtWidgets.QLabel(text)
        widget.setStyleSheet(style)
        widget.setTextFormat(QtCore.Qt.PlainText)
        return widget
    h = QtWidgets.QHBoxLayout()
    h.addWidget(label("下位机反馈弹速", "font-size:16px; font-weight:600;"))
    h.addStretch()
    tag = label("", "")
    h.addWidget(tag)
    box.addLayout(h)
    center = QtWidgets.QHBoxLayout()
    center.setSpacing(10)
    value = label("—", "font-family:'DejaVu Sans'; font-size:52px; font-weight:700;")
    center.addWidget(value)
    center.addWidget(label("m/s", "font-size:19px; color:#496078; padding-top:20px;"))
    center.addStretch()
    box.addLayout(center)
    divider = QtWidgets.QFrame()
    divider.setFixedHeight(1)
    divider.setStyleSheet("background:#d8e1ea;")
    box.addWidget(divider)
    footer = QtWidgets.QHBoxLayout()
    stamp = label("", "font-size:14px; color:#435972;")
    age = label("", "font-size:14px; color:#435972;")
    footer.addWidget(stamp)
    footer.addStretch()
    footer.addWidget(age)
    box.addLayout(footer)
    reader = Reader()
    app.aboutToQuit.connect(reader.close)
    w.setToolTip("被动接收下位机弹速反馈。时间为 AX650 收帧时间，非测速时刻。")
    def tick():
        state, val, ts, lag = reader.read()
        if tag.text() != state:
            tag.setText(state)
            ink, paper = ("#00625b", "#d8f3ed") if val is not None else ("#87460b", "#ffebce")
            tag.setStyleSheet("font-size:13px; padding:3px 9px; border-radius:6px; color:"+ink+"; background:"+paper+";")
        value.setText(f"{val:.2f}" if val is not None else "—")
        stamp.setText("接收时间  " + ts)
        age.setText(f"{lag} ms 前" if lag is not None else "仅接收")
    tick()
    timer = QtCore.QTimer(w)
    timer.timeout.connect(tick)
    timer.setTimerType(QtCore.Qt.PreciseTimer)
    timer.start(INTERVAL_MS)
    w.setFixedSize(max(338, w.sizeHint().width()), max(168, w.sizeHint().height()))
    screen = app.primaryScreen().availableGeometry()
    w.move(screen.right() - w.width() - 26, screen.top() + 42)
    w.show()
    return app.exec_()

if __name__ == "__main__":
    raise SystemExit(main())
