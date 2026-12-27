"""Pure offline checks, no CAN device or network required."""
import json
import math
from pathlib import Path
import tempfile
import unittest

from pose_communication_workbench import quaternion_from_bytes, parse_influx, euler_zyx
from records import read_history, vision_row
from telemetry import Monitor, preview, difference, NS

CFG = dict(path="unit-test", yaw_offset_deg=-2, pitch_offset_deg=0)


class Tests(unittest.TestCase):
    def setUp(self):
        self.m = Monitor(CFG)

    def packet(self, line, ms=0):
        self.m.observe(dict(source="udp", host_monotonic_ns=NS+ms*1000000,
                            fields=parse_influx(line.encode())))

    def test_split_and_expiry(self):
        self.packet("vision/debug command_valid=1,cmd_yaw_rad=0.3,cmd_pitch_rad=-0.1")
        self.packet("project/feedback valid=1,yaw=0.2,pitch=-0.05,roll=0", 1)
        self.packet("project/tx valid=1,control=1,yaw=0.25,pitch=-0.1,age_ms=5", 2)
        self.packet("vision cmd_yaw=999,cmd_pitch=999", 3)
        row = self.m.snapshot(NS+5_000_000)
        for name, rad in [("command",.3), ("feedback",.2), ("tx",.25), ("tx_error",.05)]:
            self.assertAlmostEqual(row[name+"_yaw_deg"], math.degrees(rad))
        row = self.m.snapshot(NS*2)
        for k in ("command_yaw_deg","feedback_yaw_deg","tx_yaw_deg","tx_error_yaw_deg"):
            self.assertIsNone(row.get(k))
        self.assertEqual(self.m.counts["gaps"], 1)

    def test_inactive_and_stale(self):
        self.packet("project/tx valid=1,control=0,yaw=0.1,pitch=0,age_ms=2")
        self.packet("vision/debug command_valid=0,cmd_yaw_rad=0,cmd_pitch_rad=0")
        row = self.m.snapshot(NS)
        self.assertFalse(row["tx_active"])
        self.assertTrue(row["tx_fresh"])
        self.assertIsNone(row.get("command_yaw_deg"))
        self.packet("project/tx valid=1,control=1,yaw=0.1,pitch=0,age_ms=900")
        self.assertFalse(self.m.snapshot(NS)["tx_fresh"])
        self.packet("project/tx valid=1,control=1,yaw=0.1,pitch=0")
        self.assertFalse(self.m.snapshot(NS)["tx_fresh"])
        with self.assertRaises(ValueError):
            self.packet("vision/debug cmd_yaw_rad=nan")

    def test_simulation(self):
        v = preview(CFG, (-2,0), command=(10,3))
        self.assertEqual(v["preview_yaw_deg"], 10)
        self.assertTrue(v["baseline_inferred"])
        self.assertIsNone(v["target_yaw_raw_deg"])
        v = preview(CFG, (1,2), tx=(10,3))
        self.assertAlmostEqual(v["preview_yaw_deg"], 10+math.degrees(3/57.3))
        self.assertAlmostEqual(v["preview_pitch_deg"], 3-math.degrees(2/57.3))
        self.assertLess(preview(CFG, (0,5), fixed=(0,0))["preview_pitch_deg"], 0)
        self.assertIsNone(preview(CFG, (1,1))["preview_yaw_deg"])
        self.assertEqual(difference((179,2),(-179,3)), (-2, -1))

    def test_recording_active_copies_from_debug_packet(self):
        # Main's debug datagram (recording_active) and CommandGener's debug
        # datagram (command_valid/cmd_*) arrive separately on the same path.
        self.packet("vision/debug recording_active=1")
        self.packet("vision/debug command_valid=0,cmd_yaw_rad=0,cmd_pitch_rad=0", 20)
        self.assertIs(self.m.snapshot(NS + 40_000_000)["recording_active"], True)
        self.packet("vision/debug recording_active=0", 60)
        self.assertIs(self.m.snapshot(NS + 80_000_000)["recording_active"], False)

    def test_project_restart(self):
        self.packet("vision/debug command_valid=1,cmd_yaw_rad=0.2,cmd_pitch_rad=0.1")
        self.packet("project/tx valid=1,control=1,yaw=0.1,pitch=0,age_ms=2")
        self.m.observe(dict(source="can",host_monotonic_ns=NS,source_valid=True,
                            feedback_yaw_deg=1,feedback_pitch_deg=2))
        self.m.reset_udp()
        row = self.m.snapshot(NS)
        self.assertIsNone(row.get("command_yaw_deg"))
        self.assertFalse(row["tx_active"])
        self.assertFalse(row["udp_alive"])
        self.assertEqual(row["feedback_yaw_deg"],1)

    def test_raw_history(self):
        records = []
        for i, s in enumerate(["0000000000002710","000000000000d8f0","0000000000000000"]):
            packet = quaternion_from_bytes(bytes.fromhex(s), 8)
            r = dict(source="can",host_monotonic_ns=NS+i*1000000,dlc=8,raw_bytes=packet["raw_bytes"])
            records.append(r)
            self.m.observe(dict(r, **{k:v for k,v in packet.items() if k!="raw_bytes"}))
        self.assertEqual(self.m.counts["flips"],1)
        self.assertEqual(self.m.counts["jumps"],0)
        self.assertEqual(self.m.counts["invalid"],1)
        self.assertEqual(euler_zyx([1,0,0,0]),(0,0,0))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/"raw_records.jsonl"
            path.write_text("\n".join(json.dumps(r) for r in records), encoding="utf8")
            hist = read_history(path,CFG)
            self.assertEqual(hist[0]["feedback_yaw_deg"],0)
            self.assertIsNone(hist[2].get("feedback_yaw_deg"))

    def test_session_command_not_tx(self):
        v = vision_row({"command_snapshot": {"control":True,"generated_host_steady_ns":NS,
                                             "yaw_rad":.2,"pitch_rad":.05},
                         "communication_snapshot_observed_host_ns":NS+10000,
                         "communication":{"simulated":True}})
        self.assertTrue(v["command_valid"])
        self.assertTrue(v["simulated_session"])
        self.assertIsNone(v.get("tx_yaw_deg"))

    def test_realtime_compensation_fields(self):
        self.packet("vision/debug command_valid=1,cmd_yaw_rad=0.2,cmd_pitch_rad=0.03,"
                    "shoot_requested=1,horizon_distance_m=2.5,yaw_offset_deg=-2,"
                    "pitch_offset_deg=0.5,pre_comp_yaw_rad=0.2349,pre_comp_pitch_rad=-0.065")
        row = self.m.snapshot(NS + 5_000_000)
        self.assertAlmostEqual(row["pre_comp_yaw_deg"], math.degrees(0.2349))
        self.assertAlmostEqual(row["pre_comp_pitch_deg"], math.degrees(-0.065))
        self.assertEqual(row["applied_yaw_offset_deg"], -2)
        self.assertEqual(row["applied_pitch_offset_deg"], .5)
        self.assertIs(row["command_shoot"], True)
        self.assertAlmostEqual(row["command_horizon_distance_m"], 2.5)

        # A TX snapshot carries all bytes fields plus shoot and distance.
        self.packet("project/tx valid=1,control=1,shoot=1,age_ms=8,yaw=0.19,pitch=0.025,"
                    "horizon_distance=2.4", 6)
        row = self.m.snapshot(NS + 7_000_000)
        self.assertTrue(row["tx_fresh"])
        self.assertIs(row["tx_shoot"], True)
        self.assertAlmostEqual(row["tx_horizon_distance_m"], 2.4)

        # Feedback speed/mode are kept separately from the feedback yaw/pitch.
        self.packet("project/feedback valid=1,yaw=0.2,pitch=0.01,roll=0.0,"
                    "bullet_speed=25.0,mode=1,shoot_mode=2,ft_angle=0.0", 7)
        row = self.m.snapshot(NS + 8_000_000)
        self.assertTrue(row["feedback_valid"])
        self.assertEqual(row["feedback_bullet_speed_mps"], 25.0)
        self.assertEqual(row["feedback_mode"], 1)
        self.assertEqual(row["feedback_shoot_mode"], 2)

        # Without a fresh feedback packet the lower link is explicitly absent.
        row = self.m.snapshot(NS + 600_000_000)
        self.assertFalse(row["feedback_valid"])
        self.assertIsNone(row.get("feedback_yaw_deg"))


if __name__ == "__main__":
    unittest.main()
