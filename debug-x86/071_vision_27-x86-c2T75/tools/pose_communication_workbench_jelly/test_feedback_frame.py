"""Offline display checks. No CAN, control, network listener, or device access."""
import math
from pathlib import Path
import tempfile
import unittest

import yaml

from pose_communication_workbench import euler_zyx, parse_config, parse_influx
from telemetry import IDENTITY, Monitor, NS, checked_mount, mounted_feedback, wrap

M = (0, -1, 0, 1, 0, 0, 0, 0, 1)


def quaternion(axis, angle):
    a = math.radians(angle / 2)
    q = [math.cos(a), 0., 0., 0.]
    q[axis + 1] = math.sin(a)
    return q


def from_can(q, when=NS):
    r, p, y = euler_zyx(q)
    return dict(source="can", source_valid=True, host_monotonic_ns=when,
                q_normalized_wxyz=q, q_raw_wxyz=list(q),
                feedback_roll_deg=r, feedback_pitch_deg=p, feedback_yaw_deg=y)


def from_udp(q, when=NS, full=True):
    r, p, y = map(math.radians, euler_zyx(q))
    msg = f"project/feedback valid=1i,yaw={y},pitch={p}"
    if full:
        msg += f",roll={r}"
    return dict(source="udp", host_monotonic_ns=when, fields=parse_influx(msg.encode()))


class DisplayTests(unittest.TestCase):
    def assert_axes(self, observed, expected):
        for a, b in zip(observed, expected):
            self.assertAlmostEqual(wrap(a - b), 0, places=7)

    def test_known_axes_and_sign(self):
        for axis, want in enumerate(((0, -19, 0), (0, 0, 19), (19, 0, 0))):
            q = quaternion(axis, 19)
            for sign in (1., -1.):
                self.assert_axes(mounted_feedback(from_can([sign*v for v in q]), M), want)

    def test_can_udp_expiry_and_raw(self):
        m = Monitor(dict(R_gimbal2imubody=M, imu_timeout_ms=100))
        q = [0.5, 0.5, 0.5, 0.5]
        msg = from_can(q)
        m.observe(msg)
        m.observe(from_udp(q, NS + 80_000_000))
        c = m.snapshot(NS + 90_000_000)
        self.assertEqual(c["feedback_source"], "can")
        self.assertEqual(c["q_raw_wxyz"], q)
        self.assertEqual(c["q_normalized_wxyz"], q)
        u = m.snapshot(NS + 150_000_000)
        self.assertEqual(u["feedback_source"], "udp")
        axes = ["feedback_"+k+"_deg" for k in ("yaw", "pitch", "roll")]
        self.assert_axes([c[k] for k in axes], [u[k] for k in axes])
        self.assertEqual(q, [0.5]*4)
        self.assertFalse(m.snapshot(NS + 350_000_000)["feedback_valid"])

    def test_missing_udp_roll_and_invalid_can_no_raw_substitution(self):
        m = Monitor(dict(R_gimbal2imubody=M))
        m.observe(from_udp(quaternion(1, 15), full=False))
        m.observe(dict(source="can", source_valid=False, host_monotonic_ns=NS))
        row = m.snapshot(NS + 1)
        self.assertFalse(row["feedback_valid"])
        self.assertTrue(row["feedback_incomplete"])
        self.assertIsNone(row.get("feedback_pitch_deg"))
        self.assertIsNone(row.get("feedback_yaw_deg"))

    def test_geometry_validation(self):
        for bad in ((1, 2), (0,)*9, (1,0,0,0,1,0,0,0,-1),
                    (*M[:8], float("nan")), (*M[:8], True)):
            with self.assertRaises(ValueError):
                checked_mount(bad)
        self.assert_axes(mounted_feedback(from_can(quaternion(1, 22)), IDENTITY), (0, 22, 0))
        self.assert_axes(mounted_feedback(from_can(quaternion(0, 90)), M), (0, -90, 0))

    def test_only_jelly_calibration_and_config_driven_rotation(self):
        with tempfile.TemporaryDirectory() as loc:
            folder = Path(loc)
            p = folder/"standard4_T75.yaml"
            presets = folder/"calibration_presets.yaml"
            item = dict(label="果冻步兵", R_gimbal2imubody=list(M), R_camera2gimbal=list(IDENTITY),
                        t_camera2gimbal=[0,0,0], camera_matrix=list(IDENTITY), distort_coeffs=[0]*5)
            presets.write_text(yaml.safe_dump(dict(parameter3=item)))
            p.write_text(yaml.safe_dump(item))
            self.assertEqual(parse_config(p)["R_gimbal2imubody"], M)
            item["R_gimbal2imubody"] = list(IDENTITY)
            p.write_text(yaml.safe_dump(item))
            with self.assertRaises(ValueError):
                parse_config(p)
            presets.write_text(yaml.safe_dump(dict(parameter3=item)))
            self.assertEqual(parse_config(p)["R_gimbal2imubody"], IDENTITY)

    def test_parser_keeps_escapes(self):
        self.assertEqual(parse_influx(b"sample a=1i,b=false"), {"sample/a": 1, "sample/b": False})
        self.assertEqual(parse_influx(br"path\ a x\,y=2i,ok=true"), {"path a/x,y": 2, "path a/ok": True})


if __name__ == "__main__":
    unittest.main()
