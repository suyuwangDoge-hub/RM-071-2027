"""No camera, board, telemetry port or production binary required."""
from pathlib import Path
import os
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from watch_project import ProjectWatch, Run, DEFAULT_CONFIG, TARGET, running, publisher_ports


class WatchTests(unittest.TestCase):
    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux procfs layout")
    def test_project_identity(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d).resolve()/"T75"
            cfg = root / DEFAULT_CONFIG
            cfg.parent.mkdir(parents=True)
            cfg.write_text("{}", encoding="utf-8")
            processes = root.parent/"proc"
            fake = processes/"4321"
            fake.mkdir(parents=True)
            (fake/"cwd").symlink_to(root)
            (fake/"stat").write_text("4321 (mt_auto_aim_deb) S " + "0 "*18+"121 0")
            (fake/"exe").symlink_to(root/"build"/TARGET)
            def read(*args):
                (fake/"cmdline").write_bytes(b"\0".join(map(os.fsencode, [TARGET, *args]))+b"\0")
                return running(root, processes)
            self.assertEqual(read(), {Run(4321,121,cfg,"实时监视")})
            self.assertEqual(read(str(cfg),"--recognition-only"), {Run(4321,121,cfg,"仅识别")})
            self.assertEqual(read("--video=test.avi"), {Run(4321,121,cfg,"视频回放")})
            self.assertFalse(read("--help"))
            self.assertFalse(read("configs/other.yaml"))
            cfg.write_text("communication_enabled: false\n", encoding="utf-8")
            self.assertEqual(read(), {Run(4321,121,cfg,"实时监视")})
            (fake/"exe").unlink()
            (fake/"exe").symlink_to(root.parent/"older"/TARGET)
            self.assertFalse(read())

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux procfs layout")
    def test_port_ownership(self):
        import socket
        run = Run(os.getpid(), 0, DEFAULT_CONFIG, "实时监视")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.bind(("127.0.0.1", 0))
            port = udp.getsockname()[1]
            self.assertIn(port, publisher_ports({run}))
            self.assertFalse(publisher_ports({run, Run(2, 0, DEFAULT_CONFIG, "实时监视")}))
            self.assertFalse(publisher_ports({Run(run.pid, 0, DEFAULT_CONFIG, "仅识别")}))
        self.assertNotIn(port, publisher_ports({run}))

    @patch("watch_project.running")
    def test_reuse_close_and_restart(self, scan):
        create = Mock()
        watch = ProjectWatch(Path("/test"), create)
        a = Run(100, 12, DEFAULT_CONFIG, "实时监视")
        b = Run(100, 35, DEFAULT_CONFIG, "仅识别")
        scan.side_effect = [set(), {a}, {a}, {a}, {b}, set()]
        watch.check()
        create.assert_not_called()
        watch.check()
        watch.check()
        create.assert_called_once()
        watch.forget()
        watch.check()
        create.assert_called_once()
        watch.check()
        self.assertEqual(create.call_count, 2)
        watch.check()
        create.return_value.project_changed.assert_called_with(set(), False)


if __name__ == "__main__":
    unittest.main()
