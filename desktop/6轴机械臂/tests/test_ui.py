"""Desktop behavior checks without touching physical serial ports."""
import copy
import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication

from robot_arm.config import BusConfig, RobotConfig
from robot_arm.ui import ConfigDialog, MainWindow


class UiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_configuration_editor_round_trip_single_port(self):
        config = RobotConfig.default()
        config.buses[0].port = "COM8"
        config.buses[0].checksum = "xor"
        config.axes[4].direction = -1
        config.axes[3].zero_motor_deg = 123.4
        dialog = ConfigDialog(config)
        actual = dialog.collect()
        self.assertEqual(dialog.buses.rowCount(),1)
        self.assertEqual(config, actual)
        dialog.close()

    def test_unsafe_pose_payloads_are_rejected(self):
        for payload in (None, {}, [{"name":"P", "joint_deg":[0]*5}],
                        [{"name":"P", "joint_deg":[0]*5+[float("nan")]}],
                        [{"name":"P", "joint_deg":[0]*6}]*2):
            with self.subTest(payload=payload), self.assertRaises((ValueError, TypeError)):
                MainWindow.validate_poses(payload)
        actual = MainWindow.validate_poses({"poses":[{"name":"准备位", "joint_deg":[0,1,2,3,4,5]}]})
        self.assertEqual(actual[0]["joint_deg"], [0.,1.,2.,3.,4.,5.])

    def test_stop_and_reference_states_gate_motion(self):
        window = MainWindow(RobotConfig.default())
        try:
            self.assertEqual(list(window.port_selectors),["A"])
            self.assertFalse(window.run_all.isEnabled())
            state = dict(connected=True, simulation=False, latched=False,
                         referenced=True, setup_confirmed=True, busy=False,
                         axes=[dict(joint_deg=0., motor_deg=0., enabled=True,
                                    online=True, reached=True, fault="", voltage=24.) for _ in range(6)])
            window.update_snapshot(state)
            self.assertTrue(window.run_all.isEnabled())
            self.assertTrue(all(card.run.isEnabled() for card in window.cards))
            self.assertFalse(window.config_button.isEnabled())
            for field, value in (("latched", True), ("referenced", False), ("setup_confirmed", False), ("busy", True)):
                blocked = copy.deepcopy(state)
                blocked[field] = value
                window.update_snapshot(blocked)
                self.assertFalse(window.run_all.isEnabled(), field)
                self.assertFalse(any(card.run.isEnabled() for card in window.cards), field)
            failed_axis = copy.deepcopy(state)
            failed_axis["axes"][2]["fault"] = "堵转"
            window.update_snapshot(failed_axis)
            self.assertFalse(window.run_all.isEnabled())
            self.assertFalse(any(card.run.isEnabled() for card in window.cards))
            window.update_snapshot(dict(connected=False, busy=True, axes=[]))
            self.assertFalse(window.mode.isEnabled())
            self.assertFalse(window.config_button.isEnabled())
            self.assertFalse(window.connect_button.isEnabled())
            partial = copy.deepcopy(state)
            for axis in partial["axes"][2:]:
                axis.update(online=False,enabled=False)
            window.update_snapshot(partial)
            self.assertTrue(window.run_all.isEnabled())
            self.assertTrue(all(card.run.isEnabled() for card in window.cards[:2]))
            self.assertFalse(any(card.run.isEnabled() for card in window.cards[2:]))
            self.assertIn("在线 2/6",window.connection_note.text())
        finally:
            window.close()


if __name__ == "__main__":
    unittest.main()
