#!/usr/bin/env python3
"""Open the realtime T75 monitor on a new process, never launch vision itself."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from functools import lru_cache
import os
from pathlib import Path
import signal
import sys

HERE = Path(__file__).resolve().parent
TARGET = "mt_auto_aim_debug"
DEFAULT_CONFIG = Path("configs/standard4_T75.yaml")


@dataclass(frozen=True)
class Run:
    pid: int
    started: int
    config: Path
    mode: str


@lru_cache(maxsize=8)
def yaml_mode(config, modified_ns, requests):
    """Mirror the launch gates: without recognition-only the upper side computes.

    communication_enabled only controls whether CAN is opened/sent by T75.
    The upper-side command telemetry is still published without a lower board.
    """
    import yaml
    try:
        cfg = yaml.safe_load(config.read_text(encoding="utf-8-sig"))
        if cfg.get("recognition_only"):
            return "仅识别"
        return "实时监视"
    except (OSError, TypeError, ValueError, AttributeError, yaml.YAMLError):
        return "配置待核实"


def match(proc: Path, root: Path):
    """Accept the selected copy only. tty, SSH and desktop share the same Linux UID."""
    try:
        exe = Path(os.readlink(proc / "exe"))
        if exe.name != TARGET or not exe.is_relative_to(root) or proc.stat().st_uid != os.getuid():
            return None
        cwd = (proc / "cwd").resolve(strict=True)
        args = [os.fsdecode(arg) for arg in (proc / "cmdline").read_bytes().split(b"\0")[1:] if arg]
        if any(a.split("=", 1)[0] in ("--help", "-h", "--usage", "-?", "--?") for a in args):
            return None
        positional = [arg for arg in args if not arg.startswith("-")]
        config = (cwd / (positional[0] if positional else DEFAULT_CONFIG)).resolve(strict=True)
        if config != (root / DEFAULT_CONFIG).resolve(strict=True):
            return None
        opts = dict((k, v if eq else "true") for k, eq, v in (a.partition("=") for a in args))
        if opts.get("--video"):
            mode = "视频回放"
        elif opts.get("--recognition-only", "").lower() in ("true", "1", "yes"):
            mode = "仅识别"
        else:
            mode = yaml_mode(config, config.stat().st_mtime_ns, opts.get("--infer-requests"))
        started = int((proc / "stat").read_text().rsplit(")", 1)[1].split()[19])
        return Run(int(proc.name), started, config, mode)
    except (OSError, ValueError, IndexError, RuntimeError):
        # A process can disappear during inspection.
        return None


def running(root, proc_dir=Path("/proc")):
    runs = set()
    for entry in proc_dir.iterdir():
        if entry.name.isdecimal():
            run = match(entry, root)
            if run:
                runs.add(run)
    return runs


def publisher_ports(runs, proc_dir=Path("/proc")):
    """Match Plotter's localhost UDP source ports to sockets held by one active process.

    An unconnected IPv4 sendto socket is normally bound to 0.0.0.0 after first use.
    This is best effort process attribution, never an authentication mechanism.
    """
    if len(runs) != 1:
        return set()
    run = next(iter(runs))
    if run.mode != "实时监视":
        return set()
    proc = proc_dir / str(run.pid)
    try:
        sockets = set()
        for fd in (proc / "fd").iterdir():
            try:
                target = os.readlink(fd)
            except OSError:
                continue
            if target.startswith("socket:["):
                sockets.add(target[8:-1])
        if not sockets:
            return set()
        ports = set()
        for line in (proc / "net/udp").read_text().splitlines()[1:]:
            fields = line.split()
            address, port = fields[1].split(":")
            if fields[9] in sockets and address in ("00000000", "0100007F"):
                ports.add(int(port, 16))
        return ports
    except (OSError, ValueError, IndexError):
        return set()


def scan(root):
    active = running(root)
    return active, publisher_ports(active)


class ProjectWatch:
    """Run inside the Qt event loop. Closing a viewer never signals the observed PID."""
    def __init__(self, root, create):
        self.root, self.create = root, create
        self.seen = set()
        self.window = None

    def check(self):
        self.apply(*scan(self.root))

    def apply(self, active, ports):
        new = active - self.seen
        changed = active != self.seen
        self.seen = active
        if new and self.window is None:
            self.open_window()
        if self.window is not None:
            if changed:
                self.window.project_changed(active, bool(new))
            self.window.project_ports = ports

    def open_window(self):
        try:
            self.window = self.create()
            self.window.closed.connect(self.forget)
        except Exception as exc:
            print(f"T75 工作台启动失败，请检查配置和依赖 {exc}", file=sys.stderr, flush=True)
            self.window = None

    def show(self):
        if self.window is None:
            self.open_window()
            if self.window is None:
                return
            self.window.project_changed(self.seen, bool(self.seen))
            self.window.project_ports = publisher_ports(self.seen)
        self.window.showNormal()
        self.window.raise_()
        self.window.activateWindow()

    def forget(self):
        self.window = None


def main():
    parser = argparse.ArgumentParser(description="跟随指定 T75 目录，只打开监视窗口")
    parser.add_argument("--project", type=Path, default=HERE.parent.parent)
    parser.add_argument("--show", action="store_true", help="同时显示当前工作台")
    parser.add_argument("--check", action="store_true", help="只检查目录和已运行实例")
    args = parser.parse_args()
    root = args.project.expanduser().resolve()
    cfg = root / DEFAULT_CONFIG
    if not cfg.is_file():
        parser.error(f"找不到项目配置 {cfg}")
    print(f"T75 project={root} config={cfg}", flush=True)
    if args.check:
        print("matching instances:", sorted(r.pid for r in running(root)))
        return
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("需要在 Linux 图形会话里运行")
    from PyQt5.QtWidgets import QApplication
    from PyQt5.QtCore import QObject, QTimer, QLockFile, QStandardPaths, Qt, pyqtSignal
    from concurrent.futures import ThreadPoolExecutor
    from pose_communication_workbench import create_viewer
    app = QApplication(sys.argv[:1])
    app.setQuitOnLastWindowClosed(False)
    lock = QLockFile(QStandardPaths.writableLocation(QStandardPaths.RuntimeLocation)
                     + "/t75-pose-watch.lock")
    lock.setStaleLockTime(0)
    if not lock.tryLock(0):
        parser.error("本次用户会话中已运行 T75 工作台联动，请勿重复启动")
    output = Path.home() / "aimbot/experiments/pose_communication_workbench/runs"
    watcher = ProjectWatch(root, lambda: create_viewer(cfg, output))
    def shutdown(*_):
        if watcher.window:
            watcher.window.close()
        app.quit()

    # Defer Qt work to the event loop even when a signal interrupts creation or paint.
    signal.signal(signal.SIGINT, lambda *_: QTimer.singleShot(0, shutdown))
    signal.signal(signal.SIGTERM, lambda *_: QTimer.singleShot(0, shutdown))
    signal.signal(signal.SIGUSR1, lambda *_: QTimer.singleShot(0, watcher.show))

    class Scanner(QObject):
        ready = pyqtSignal(object, object)
        pending = None

        def request(self):
            if self.pending is None or self.pending.done():
                self.pending = worker.submit(self.inspect)

        def inspect(self):
            try:
                self.ready.emit(*scan(root))
            except OSError as exc:
                print(f"无法读取进程信息 {exc}", file=sys.stderr, flush=True)
                self.ready.emit(set(), set())

    scanner = Scanner()
    scanner.ready.connect(watcher.apply, Qt.QueuedConnection)
    timer = QTimer()
    timer.timeout.connect(scanner.request)
    with ThreadPoolExecutor(max_workers=1, thread_name_prefix="t75-observer") as worker:
        scanner.request()
        if args.show:
            watcher.show()
        timer.start(650)
        return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
