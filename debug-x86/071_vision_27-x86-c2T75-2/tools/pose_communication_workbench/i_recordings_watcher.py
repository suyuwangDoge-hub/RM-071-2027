"""Pull completed AutoTuning zips from the i small computer to D:\\RM\\debug.

The T75 workbench on i writes each package to
  /home/i/aimbot/071_vision_27-x86-c2T75-2/auto_runs/AutoTuning_*.zip
This tiny host-side watcher polls that directory over SSH + SFTP and copies new
zips atomically into D:\\RM\\debug. It is independent of the DSH process and is
started at Windows login by the i_recordings_watcher.vbs Startup script.
"""
from __future__ import annotations

import logging
import os
import time
from pathlib import Path

import paramiko

HOST = "192.168.1.50"
USER = "i"
KEY = Path.home() / ".ssh" / "codex_vm_ed25519"
REMOTE_DIR = "/home/i/aimbot/071_vision_27-x86-c2T75-2/auto_runs"
DEST_DIR = Path(r"D:\RM\debug")
LOG_PATH = Path(__file__).resolve().with_name("i_recordings_watcher.log")
POLL_SECONDS = 2.0


def main():
    logging.basicConfig(
        filename=str(LOG_PATH), level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s")
    DEST_DIR.mkdir(parents=True, exist_ok=True)
    pending = {}  # filename -> last remote size; a size seen twice is stable
    last_error = None
    logging.info("watcher started; %s:%s -> %s", HOST, REMOTE_DIR, DEST_DIR)
    while True:
        try:
            client = paramiko.SSHClient()
            client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            client.connect(HOST, username=USER, key_filename=str(KEY), timeout=4,
                           banner_timeout=4, auth_timeout=4, allow_agent=False,
                           look_for_keys=False)
            sftp = client.open_sftp()
            try:
                entries = sftp.listdir_attr(REMOTE_DIR)
                for entry in entries:
                    name = entry.filename
                    if not name.lower().endswith(".zip") or entry.st_size <= 0:
                        continue
                    size = int(entry.st_size)
                    dest = DEST_DIR / name
                    try:
                        if dest.exists() and dest.stat().st_size == size:
                            pending.pop(name, None)
                            continue
                    except OSError:
                        pass
                    # Avoid grabbing a zip that is still being written by
                    # session_to_package: it must have the same size on two polls.
                    if pending.get(name) != size:
                        pending[name] = size
                        continue
                    temp = dest.with_name("." + name + ".part")
                    try:
                        sftp.get(f"{REMOTE_DIR}/{name}", str(temp))
                        if temp.stat().st_size != size:
                            logging.warning("size changed while downloading %s; retry", name)
                            try:
                                temp.unlink()
                            except OSError:
                                pass
                            pending.pop(name, None)
                            continue
                        os.replace(str(temp), str(dest))
                        pending.pop(name, None)
                        logging.info("synced %s (%d bytes)", name, size)
                    except Exception as exc:
                        try:
                            if temp.exists():
                                temp.unlink()
                        except OSError:
                            pass
                        pending.pop(name, None)
                        logging.warning("download %s failed: %s", name, exc)
            finally:
                try:
                    sftp.close()
                except Exception:
                    pass
                client.close()
            if last_error is not None:
                logging.info("connection restored")
                last_error = None
        except Exception as exc:
            message = f"{type(exc).__name__}: {exc}"
            if message != last_error:
                logging.warning("waiting for i (%s)", message)
                last_error = message
        time.sleep(POLL_SECONDS)


if __name__ == "__main__":
    main()
