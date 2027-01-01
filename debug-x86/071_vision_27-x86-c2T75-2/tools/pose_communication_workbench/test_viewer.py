"""Live-only viewer checks. Uses no CAN, camera, production process or UDP publisher."""
import json
import math
import os
import shutil
import tempfile
import time
import unittest
import yaml
from pathlib import Path
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
try:
    from PyQt5.QtWidgets import QApplication
    from viewer import (
        CALIBRATION_KEYS, PRESET_KEYS, TRACKER_KEYS, TUNING_KEYS, Workbench,
        load_calibration_presets, matching_calibration_id,
        set_calibration_in_text, set_fixed_enabled_in_text,
        set_pnp_calibration_in_text, set_precise_fire_enabled_in_text,
    )
except ImportError:
    QApplication = None

from pose_communication_workbench import LatestQueue, parse_config, parse_influx
from watch_project import Run, DEFAULT_CONFIG


@unittest.skipUnless(QApplication, "PyQt5 required")
class ViewerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.cfg = dict(path=str(self.folder / "test.yaml"), yaw_offset_deg=-2,
                        pitch_offset_deg=0, live_offset_port=9871,
                        fixed_command_port=9872,
                        fixed_command=dict(enabled=True, control=True, shoot=False,
                                           yaw_deg=0.0, pitch_deg=0.0,
                                           horizon_distance_m=0.0),
                        precise_fire=dict(available=True, enabled=True),
                        telemetry_port=9870)
        self.w = Workbench(self.cfg, self.folder, LatestQueue(), [])
        self.addCleanup(self.w.close)
        self.run1 = Run(17, 20, DEFAULT_CONFIG, "实时监视")
        self.w.project_changed({self.run1}, True)
        self.w.project_ports = {40000}

    def receive(self, payload, port=40000):
        self.w.inbox.put(dict(source="udp", host_monotonic_ns=time.monotonic_ns(),
                              fields=parse_influx(payload), peer=["127.0.0.1", port]))
        self.w.tick()

    def test_live_data_and_missing_lower_board(self):
        w = self.w
        self.assertEqual(w.fb_value.text(), "没有下位机")

        # Command packet: pre-compensation angles, applied offsets, generated command.
        self.receive(b"vision/debug command_valid=1,cmd_yaw_rad=0.2,cmd_pitch_rad=0.03,"
                     b"shoot_requested=0,horizon_distance_m=2.5,yaw_offset_deg=-2,"
                     b"pitch_offset_deg=0,pre_comp_yaw_rad=0.2349,pre_comp_pitch_rad=-0.065")
        self.assertIn("含补偿", w.gen_value.text())
        self.assertIn(f"{math.degrees(0.2):+.2f}°", w.gen_value.text())
        self.assertIn(f"{math.degrees(0.2349):+.2f}°", w.pre_value.text())
        self.assertIn(f"{math.degrees(-0.065):+.2f}°", w.pre_value.text())
        self.assertIn("2.50 m", w.gen_value.text())
        # With no lower board, the calculated command is still the main value.
        self.assertIn(f"{math.degrees(0.2):+.2f}°", w.tx_value.text())
        self.assertIn("上位机计算结果（未发送）", w.tx_note.text())
        self.assertEqual(w.fb_value.text(), "没有下位机")
        self.assertIn("上位机数据仍照常显示", w.fb_note.text())
        self.assertIn("生效值：Yaw -2.000°", w.applied_label.text())

        # Actual TX snapshot.
        self.receive(b"project/tx valid=1,control=1,shoot=0,age_ms=8,yaw=0.19,"
                     b"pitch=0.025,horizon_distance=2.4")
        self.assertIn(f"{math.degrees(0.19):+.2f}°", w.tx_value.text())
        self.assertIn("TX 快照", w.tx_note.text())
        self.assertIn("control 1", w.tx_note.text())
        self.assertIn("距离 2.400 m", w.tx_note.text())

        # Lower board -> upper feedback.
        self.receive(b"project/feedback valid=1,yaw=0.2,pitch=0.01,roll=0.0,"
                     b"bullet_speed=25.0,mode=1,shoot_mode=2,ft_angle=0.0")
        self.assertNotEqual(w.fb_value.text(), "没有下位机")
        self.assertIn("25.00 m/s", w.fb_note.text())
        self.assertIn("auto_aim", w.fb_note.text())

    def test_live_offset_edit_sends_loopback(self):
        w = self.w
        sent = []

        def capture(data, address):
            sent.append((json.loads(data.decode("utf-8")), address))
            return len(data)

        original_socket = w.live_socket
        w.live_socket = Mock()
        original_socket.close()
        w.live_socket.sendto.side_effect = capture
        w.offset_boxes["yaw"].setValue(20)
        self.assertEqual(sent[-1][0], {"yaw_offset_deg": 20.0, "pitch_offset_deg": 0.0})
        self.assertEqual(sent[-1][1], ("127.0.0.1", 9871))
        w.offset_boxes["pitch"].setValue(3)
        self.assertEqual(sent[-1][0], {"yaw_offset_deg": 20.0, "pitch_offset_deg": 3.0})
        w.set_offsets(0, 0)
        self.assertEqual(sent[-1][0], {"yaw_offset_deg": 0.0, "pitch_offset_deg": 0.0})
        w.restore()
        self.assertAlmostEqual(w.offset_boxes["yaw"].value(), -2)
        self.assertAlmostEqual(w.offset_boxes["pitch"].value(), 0)
        self.assertEqual(sent[-1][0], {"yaw_offset_deg": -2.0, "pitch_offset_deg": 0.0})

        # The running T75 publishes the offsets actually applied by Aimer.
        self.receive(b"vision/debug command_valid=1,cmd_yaw_rad=0.2,cmd_pitch_rad=0.03,"
                     b"yaw_offset_deg=20,pitch_offset_deg=3,pre_comp_yaw_rad=0.1,"
                     b"pre_comp_pitch_rad=-0.2")
        self.assertIn("生效值：Yaw +20.000°   Pitch +3.000°", w.applied_label.text())

    def test_fixed_command_fields_send_all_values_and_feed_curves(self):
        w = self.w
        sent = []
        original_socket = w.fixed_socket
        w.fixed_socket = Mock()
        original_socket.close()

        def capture(data, address):
            sent.append((json.loads(data.decode("utf-8")), address))
            return len(data)

        w.fixed_socket.sendto.side_effect = capture
        w.fixed_boxes["control"].setChecked(False)
        w.fixed_boxes["shoot"].setChecked(True)
        w.fixed_boxes["yaw_deg"].setValue(12.5)
        w.fixed_boxes["pitch_deg"].setValue(-4.25)
        w.fixed_boxes["horizon_distance_m"].setValue(1.5)
        w.fixed_boxes["control"].setChecked(True)
        self.assertEqual(sent[-1], (
            {"control": True, "shoot": True, "yaw_deg": 12.5,
             "pitch_deg": -4.25, "horizon_distance_m": 1.5},
            ("127.0.0.1", 9872)))
        self.assertIn("已发送固定值", w.fixed_send_note.text())

        self.receive(b"vision/debug command_valid=1,cmd_yaw_rad=0.2,cmd_pitch_rad=0.03,"
                     b"shoot_requested=0,horizon_distance_m=2.5,fixed_command=1")
        self.assertTrue(w.active_row["fixed_command"])
        self.assertIn("固定值模式：已连接", w.fixed_state.text())
        self.assertAlmostEqual(w.trend_rows[-1]["cmd_yaw"], math.degrees(0.2), places=5)
        self.assertAlmostEqual(w.trend_rows[-1]["cmd_pitch"], math.degrees(0.03), places=5)
        self.receive(b"project/feedback valid=1,yaw=0.21,pitch=0.02,roll=0.0")
        self.assertAlmostEqual(w.trend_rows[-1]["fb_yaw"], math.degrees(0.21), places=5)
        self.assertAlmostEqual(w.trend_rows[-1]["fb_pitch"], math.degrees(0.02), places=5)

    def test_mode_switch_edits_only_fixed_command_enabled(self):
        text = (
            "communication_enabled: true\n"
            "fixed_command:\n"
            "  enabled: false  # keep comment\n"
            "  control: true\n"
            "next_section: 1\n"
        )
        changed = set_fixed_enabled_in_text(text, True)
        self.assertIn("  enabled: true  # keep comment\n", changed)
        self.assertIn("communication_enabled: true\n", changed)
        self.assertIn("  control: true\n", changed)
        self.assertIn("next_section: 1\n", changed)
        self.assertEqual(set_fixed_enabled_in_text(changed, False), text)

    def test_precise_mode_helper_and_parser(self):
        text = (
            "precise_fire:\n"
            "  enabled: false  # keep comment\n"
            "  min_angular_speed: 8.0\n"
            "fixed_command:\n"
            "  enabled: true\n"
            "next_section: 1\n"
        )
        changed = set_precise_fire_enabled_in_text(text, True)
        self.assertIn("  enabled: true  # keep comment\n", changed)
        self.assertIn("  min_angular_speed: 8.0\n", changed)
        self.assertIn("fixed_command:\n  enabled: true\n", changed)
        self.assertEqual(set_precise_fire_enabled_in_text(changed, False), text)

        root = Path(__file__).resolve().parents[2]
        cfg = parse_config(root / "configs" / "standard4_T75.yaml")
        self.assertEqual(cfg["precise_fire"], {"available": True, "enabled": True})
        self.assertFalse(cfg["fixed_command"]["enabled"])

    def test_three_mode_buttons_write_both_switches_and_relabel(self):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            for name in ("standard4_T75.yaml", "calibration.yaml",
                         "calibration_presets.yaml"):
                shutil.copy2(root / "configs" / name, folder / name)
            cfg = dict(self.cfg)
            cfg["path"] = str(folder / "standard4_T75.yaml")
            cfg["fixed_command"] = dict(self.cfg["fixed_command"], enabled=False)
            cfg["precise_fire"] = dict(available=True, enabled=True)
            w = Workbench(cfg, folder, LatestQueue(), [])
            self.addCleanup(w.close)
            w._start_switch = Mock()

            self.assertEqual(w.armor_mode_btn.text(), "瞄装甲板")
            self.assertEqual(w.center_mode_btn.text(), "瞄中心点")
            self.assertEqual(w.fixed_mode_btn.text(), "固定值发送")
            self.assertFalse(w.armor_mode_btn.isChecked())
            self.assertTrue(w.center_mode_btn.isChecked())
            self.assertFalse(w.fixed_mode_btn.isChecked())

            w.armor_mode_btn.click()
            changed = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            self.assertFalse(changed["fixed_command"]["enabled"])
            self.assertFalse(changed["precise_fire"]["enabled"])
            w._start_switch.assert_called_once_with(False, "瞄装甲板")
            self.assertTrue(w.armor_mode_btn.isChecked())
            self.assertFalse(w.center_mode_btn.isChecked())

            w.center_mode_btn.click()
            changed = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            self.assertFalse(changed["fixed_command"]["enabled"])
            self.assertTrue(changed["precise_fire"]["enabled"])
            w._start_switch.assert_called_with(False, "瞄中心点")
            self.assertFalse(w.armor_mode_btn.isChecked())
            self.assertTrue(w.center_mode_btn.isChecked())

            w.fixed_mode_btn.click()
            changed = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            self.assertTrue(changed["fixed_command"]["enabled"])
            self.assertTrue(changed["precise_fire"]["enabled"])
            w._start_switch.assert_called_with(True, "固定值发送")
            self.assertFalse(w.armor_mode_btn.isChecked())
            self.assertFalse(w.center_mode_btn.isChecked())
            self.assertTrue(w.fixed_mode_btn.isChecked())

    def test_partial_calibration_preset_stays_loadable_and_matchable(self):
        root = Path(__file__).resolve().parents[2]
        full = yaml.safe_load(
            (root / "configs" / "calibration_presets.yaml").read_text(encoding="utf-8"))
        partial = {
            "label": "本地标定",
            "caption": "仅标定字段",
            **{key: full["parameter2"][key] for key in CALIBRATION_KEYS},
        }
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "calibration_presets.yaml"
            path.write_text(yaml.safe_dump({"local_1229": partial}, allow_unicode=True),
                            encoding="utf-8")
            loaded = load_calibration_presets(path)
        self.assertEqual(list(loaded), ["local_1229"])
        active = dict(partial)
        active.update(yaw_offset=0.1, pitch_offset=0.48, exposure_ms=10, gain=6)
        active["ekf_p0_diag"] = full["parameter4"]["ekf_p0_diag"]
        self.assertEqual(matching_calibration_id(active, loaded), "local_1229")

    def test_fixed_geometry_p0_is_forced_on_load_and_write(self):
        root = Path(__file__).resolve().parents[2]
        config_text = (root / "configs" / "standard4_T75.yaml").read_text(encoding="utf-8")
        presets = yaml.safe_load(
            (root / "configs" / "calibration_presets.yaml").read_text(encoding="utf-8"))
        polluted = dict(presets["parameter2"])
        polluted["ekf_p0_diag"] = list(presets["parameter2"]["ekf_p0_diag"])
        polluted["ekf_p0_diag"][-3:] = [0.123, 0.456, 0.789]

        changed = yaml.safe_load(set_calibration_in_text(config_text, polluted))
        self.assertEqual(changed["ekf_p0_diag"][-3:], [0, 0, 0])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "calibration_presets.yaml"
            path.write_text(yaml.safe_dump({"polluted": polluted}), encoding="utf-8")
            loaded = load_calibration_presets(path)
        self.assertEqual(loaded["polluted"]["ekf_p0_diag"][-3:], [0, 0, 0])
        self.assertEqual(polluted["ekf_p0_diag"][-3:], [0.123, 0.456, 0.789])

    def test_calibration_param_buttons_write_presets_and_restart(self):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            for name in ("standard4_T75.yaml", "calibration.yaml",
                         "calibration_presets.yaml"):
                shutil.copy2(root / "configs" / name, folder / name)
            # This test starts from parameter2 regardless of the repository's
            # current active preset (which may follow robot tuning changes).
            presets = load_calibration_presets(folder / "calibration_presets.yaml")
            cfg_path = folder / "standard4_T75.yaml"
            cfg_path.write_text(
                set_calibration_in_text(cfg_path.read_text(encoding="utf-8"), presets["parameter2"]),
                encoding="utf-8")
            cfg = dict(self.cfg)
            cfg["path"] = str(cfg_path)
            w = Workbench(cfg, folder, LatestQueue(), [])
            self.addCleanup(w.close)
            original = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            self.assertEqual(w.calibration_id, "parameter2")
            self.assertTrue(w.parameter_buttons["parameter2"].isChecked())
            self.assertEqual(list(w.parameter_buttons),
                             ["parameter1", "parameter2", "parameter3", "parameter4",
                              "parameter5"])
            self.assertEqual(w.parameter_buttons["parameter2"].text(), "哨兵1")
            self.assertEqual(w.parameter_buttons["parameter3"].text(), "果冻步兵")
            self.assertEqual(w.parameter_buttons["parameter4"].text(), "哨兵2")
            self.assertEqual(w.parameter_buttons["parameter5"].text(), "哨兵3")
            w._start_switch = Mock()

            # Real button click -> writes parameter1 block/pnp and requests restart.
            w.parameter_buttons["parameter1"].click()
            w._start_switch.assert_called_once_with(True, "标定参数1")
            self.assertEqual(w.calibration_id, "parameter1")
            self.assertTrue(w.parameter_buttons["parameter1"].isChecked())
            changed = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            self.assertEqual(matching_calibration_id(changed, w.calibration_presets),
                             "parameter1")
            for key in original:
                if key not in PRESET_KEYS:
                    self.assertEqual(original[key], changed[key], key)
            self.assertEqual(changed["yaw_offset"], -2.0)
            self.assertEqual(changed["pitch_offset"], 0.0)
            for key in TUNING_KEYS:
                self.assertEqual(changed[key], w.calibration_presets["parameter1"][key], key)
            for key in TRACKER_KEYS:
                self.assertEqual(changed[key], w.calibration_presets["parameter1"][key], key)
            self.assertEqual(changed["camera_matrix"],
                             w.calibration_presets["parameter1"]["camera_matrix"])
            pnp = yaml.safe_load(
                (folder / "calibration.yaml").read_text(encoding="utf-8"))
            self.assertEqual(pnp["camera_matrix"],
                             w.calibration_presets["parameter1"]["camera_matrix"])

            # And back to parameter2.
            w.parameter_buttons["parameter2"].click()
            self.assertEqual(w._start_switch.call_count, 2)
            self.assertEqual(w.calibration_id, "parameter2")
            back = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            self.assertEqual(back, original)

            # 参数1/参数2 are complete presets: differing tuning fields must not
            # silently keep the old preset selected.
            mismatch = dict(original)
            mismatch["exposure_ms"] = original["exposure_ms"] + 1.0
            self.assertIsNone(matching_calibration_id(mismatch, w.calibration_presets))

            # The third button applies the 果冻步兵 calibration and tuning.
            w.parameter_buttons["parameter3"].click()
            self.assertEqual(w._start_switch.call_count, 3)
            self.assertEqual(w._start_switch.call_args[0], (True, "标定果冻步兵"))
            self.assertEqual(w.calibration_id, "parameter3")
            changed3 = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            for key in PRESET_KEYS:
                if key in CALIBRATION_KEYS:
                    self.assertEqual(changed3[key],
                                     w.calibration_presets["parameter3"][key], key)
                else:
                    self.assertEqual(changed3[key],
                                     w.calibration_presets["parameter3"][key], key)
            self.assertEqual(changed3["yaw_offset"], 0.44)
            self.assertEqual(changed3["pitch_offset"], 0.48)
            self.assertEqual(changed3["exposure_ms"], 10)
            self.assertEqual(changed3["gain"], 6)
            self.assertEqual(matching_calibration_id(changed3, w.calibration_presets),
                             "parameter3")

            # The fourth button uses the same 哨兵 calibration/tuning but the tighter
            # numbered-robot EKF P0 requested for 哨兵2.
            w.parameter_buttons["parameter4"].click()
            self.assertEqual(w._start_switch.call_count, 4)
            self.assertEqual(w._start_switch.call_args[0], (True, "标定哨兵2"))
            self.assertEqual(w.calibration_id, "parameter4")
            changed4 = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            p4 = w.calibration_presets["parameter4"]
            for key in PRESET_KEYS:
                self.assertEqual(changed4[key], p4[key], key)
            self.assertEqual(changed4["ekf_p0_diag"],
                             [0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.05, 4.0,
                              0, 0, 0])
            self.assertEqual(changed4["ekf_linear_accel_var"], 0.25)
            self.assertEqual(changed4["ekf_angular_accel_var"], 4.0)
            for key in CALIBRATION_KEYS + ("yaw_offset", "pitch_offset") + TUNING_KEYS:
                self.assertEqual(changed4[key], original[key], key)
            self.assertEqual(matching_calibration_id(changed4, w.calibration_presets),
                             "parameter4")

            # 哨兵3 originally differed from 哨兵2 only by the r P0. Fixed geometry
            # now forces both r/l/h P0 tails to zero, so both presets are identical
            # and matching returns the first one (parameter4).
            w.parameter_buttons["parameter5"].click()
            self.assertEqual(w._start_switch.call_count, 5)
            self.assertEqual(w._start_switch.call_args[0], (True, "标定哨兵3"))
            self.assertEqual(w.calibration_id, "parameter5")
            changed5 = yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8"))
            p5 = w.calibration_presets["parameter5"]
            for key in PRESET_KEYS:
                if key != "ekf_p0_diag":
                    self.assertEqual(changed5[key], changed4[key], key)
            self.assertEqual(changed5["ekf_p0_diag"],
                             [0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.05, 4.0,
                              0, 0, 0])
            self.assertEqual(matching_calibration_id(changed5, w.calibration_presets),
                             "parameter4")

            # And back to parameter2 (哨兵1), restoring the original config exactly.
            w.parameter_buttons["parameter2"].click()
            self.assertEqual(w._start_switch.call_count, 6)
            self.assertEqual(w.calibration_id, "parameter2")
            self.assertEqual(yaml.safe_load(
                (folder / "standard4_T75.yaml").read_text(encoding="utf-8")), original)

            # Helpers do not touch comment-only alternative calibration blocks.
            text = "x: 1\nR_gimbal2imubody: [1]\n"
            with self.assertRaises(ValueError):
                set_calibration_in_text(text, w.calibration_presets["parameter1"])
            with self.assertRaises(ValueError):
                set_pnp_calibration_in_text(text, w.calibration_presets["parameter1"])

    def test_record_button_requests_start_stop_and_shows_zip_name(self):
        w = self.w
        sent = []
        original_socket = w.record_socket
        w.record_socket = Mock()
        original_socket.close()

        def capture(data, address):
            sent.append((json.loads(data.decode("utf-8")), address))
            return len(data)

        w.record_socket.sendto.side_effect = capture
        w.record_available = True
        w.record_state = "idle"
        w.record_btn.setEnabled(True)
        w._record_request_time = 0.0

        # Start button -> UDP start -> telemetry says recording active.
        w.record_btn.click()
        self.assertEqual(sent[-1], ({"action": "start"}, ("127.0.0.1", 9874)))
        self.assertEqual(w.record_state, "starting")
        self.assertFalse(w.record_btn.isEnabled())
        self.receive(b"vision/debug command_valid=0,cmd_yaw_rad=0,cmd_pitch_rad=0,"
                     b"recording_active=1")
        self.assertEqual(w.record_state, "recording")
        self.assertEqual(w.record_btn.text(), "结束录制")
        self.assertTrue(w.record_btn.isEnabled())

        # Stop button -> wait for active=false -> packaging; then show the zip name.
        w._package_recorded_session = Mock()
        w.record_btn.click()
        self.assertEqual(sent[-1], ({"action": "stop"}, ("127.0.0.1", 9874)))
        self.assertEqual(w.record_state, "stopping")
        self.receive(b"vision/debug command_valid=0,cmd_yaw_rad=0,cmd_pitch_rad=0,"
                     b"recording_active=0")
        w._package_recorded_session.assert_called_once_with()
        self.assertEqual(w.record_state, "packaging")
        w._record_result = ("ok", "AutoTuning_2026-12-28_001.zip")
        w.tick()
        self.assertEqual(w.record_state, "idle")
        self.assertEqual(w.record_btn.text(), "开始录制")
        self.assertEqual(w.record_zip_name, "AutoTuning_2026-12-28_001.zip")
        self.assertIn("AutoTuning_2026-12-28_001.zip", w.record_note.text())

    def test_project_restart_drops_previous_udp_state(self):
        w = self.w
        data = b"vision/debug command_valid=1,cmd_yaw_rad=0.2,cmd_pitch_rad=0.03"
        self.receive(data)
        self.assertIsNotNone(w.active_row.get("command_yaw_deg"))
        w.project_changed(set(), False)
        w.tick()
        self.assertIsNone(w.active_row.get("command_yaw_deg"))
        w.project_changed({self.run1}, True)
        w.project_ports = set()
        w.project_since = time.monotonic_ns()
        self.receive(data)
        self.assertEqual(w.filtered, 1)
        self.assertIsNone(w.active_row.get("command_yaw_deg"))


if __name__ == "__main__":
    unittest.main()
