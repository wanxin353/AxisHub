"""Independent unit conversion, configuration and persistence checks."""
import json
import math
import tempfile
import unittest
from dataclasses import asdict
from pathlib import Path

from robot_arm.config import AxisConfig, BusConfig, RobotConfig


class JointConversionTests(unittest.TestCase):
    def test_all_six_ratios_and_units(self):
        config = RobotConfig.default()
        ratios = [10, 100, 50, 50, 25, 10]
        for i, (axis, ratio) in enumerate(zip(config.axes, ratios)):
            with self.subTest(joint=i + 1):
                self.assertEqual(axis.name, f"J{i + 1}")
                self.assertEqual(axis.ratio, ratio)
                self.assertAlmostEqual(axis.to_motor(3.6), 3.6 * ratio)
                self.assertAlmostEqual(axis.to_joint(36.0 * ratio), 36.0)
                # Six degrees/second is one motor RPM before gearing.
                self.assertAlmostEqual(axis.motor_rpm(6.0), ratio)
                self.assertAlmostEqual(axis.motor_rpm(-6.0), ratio)
                axis.max_accel_deg_s2 = 12
                self.assertAlmostEqual(axis.motor_acceleration(), 2 * ratio)

    def test_signed_direction_and_nonzero_motor_reference(self):
        for direction in (-1, 1):
            axis = AxisConfig("J2", 2, "A", 100, direction=direction,
                              zero_motor_deg=125.5)
            for q in (-30.0, -1.25, 0.0, 2.0, 30.0):
                with self.subTest(direction=direction, joint_deg=q):
                    motor = 125.5 + direction * q * 100
                    self.assertAlmostEqual(axis.to_motor(q), motor)
                    self.assertAlmostEqual(axis.to_joint(motor), q)
        reverse = AxisConfig("J2", 2, "A", 100, direction=-1, zero_motor_deg=125)
        self.assertEqual(reverse.to_motor(2), -75)
        self.assertEqual(reverse.to_joint(-75), 2)

    def test_motor_speed_limit_applies_after_gearing(self):
        axis = AxisConfig("J2", 2, "A", 100, max_speed_deg_s=30,
                          max_motor_rpm=300)
        axis.validate_target(0, 18)
        with self.assertRaises(ValueError):
            axis.validate_target(0, 18.01)

    def test_target_boundaries_and_invalid_targets(self):
        axis = RobotConfig.default().axes[0]
        for target in (-30, 0, 30):
            axis.validate_target(target, 1)
        for target in (-30.001, 30.001, math.nan, math.inf, -math.inf):
            with self.subTest(target=target), self.assertRaises(ValueError):
                axis.validate_target(target, 1)
        for speed in (0, -1, 5.001, math.nan, math.inf, -math.inf):
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                axis.validate_target(0, speed)


class RobotConfigValidationTests(unittest.TestCase):
    def test_default_is_one_six_axis_bus(self):
        config = RobotConfig.default()
        config.validate()
        self.assertEqual(len(config.buses), 1)
        self.assertEqual([a.bus for a in config.axes], ["A"] * 6)
        self.assertEqual([a.address for a in config.axes], list(range(1, 7)))

    def test_each_joint_parameter_rejects_nan_and_infinity(self):
        fields = ("ratio", "zero_motor_deg", "min_deg", "max_deg",
                  "max_speed_deg_s", "max_accel_deg_s2", "max_motor_rpm")
        for field in fields:
            for value in (math.nan, math.inf, -math.inf):
                config = RobotConfig.default()
                setattr(config.axes[0], field, value)
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    config.validate()

    def test_invalid_joint_ranges(self):
        invalid = [("ratio", 0), ("ratio", -10), ("direction", 0),
                   ("direction", 2), ("min_deg", 31), ("min_deg", 1),
                   ("max_deg", -1), ("max_speed_deg_s", 0),
                   ("max_accel_deg_s2", 0), ("max_motor_rpm", 0),
                   ("max_motor_rpm", 3000.1),
                   ("max_accel_deg_s2", 65536 * 6 / 10)]
        for field, value in invalid:
            config = RobotConfig.default()
            setattr(config.axes[0], field, value)
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                config.validate()

    def test_requires_six_axes(self):
        for length in (0, 5, 7):
            config = RobotConfig.default()
            config.axes = (config.axes + config.axes[:1])[:length]
            with self.subTest(length=length), self.assertRaises(ValueError):
                config.validate()

    def test_addresses_are_integer_unicast_and_unique_per_bus(self):
        for address in (0, -1, 256, 1.0, True, "1"):
            config = RobotConfig.default()
            config.axes[0].address = address
            with self.subTest(address=address), self.assertRaises(ValueError):
                config.validate()
        config = RobotConfig.default()
        config.axes[1].address = config.axes[0].address
        with self.assertRaises(ValueError):
            config.validate()
        # All six axes share the same port, so even J1/J4 must be unique.
        config = RobotConfig.default()
        config.axes[3].address = config.axes[0].address
        with self.assertRaises(ValueError):
            config.validate()

    def test_one_port_accepts_all_six_axes_and_rejects_second_bus(self):
        config = RobotConfig.default()
        config.validate()
        config.buses.append(BusConfig("B"))
        with self.assertRaises(ValueError):
            config.validate()

    def test_bus_names_ports_and_axis_membership(self):
        changes = (
            lambda c: c.buses.clear(),
            lambda c: c.buses.append(BusConfig("B")),
            lambda c: setattr(c.buses[0], "name", ""),
            lambda c: setattr(c.axes[0], "bus", "missing"),
            lambda c: setattr(c.buses[0], "baudrate", 12345),
            lambda c: setattr(c.buses[0], "checksum", "modbus"),
        )
        for i, change in enumerate(changes):
            config = RobotConfig.default()
            change(config)
            with self.subTest(change=i), self.assertRaises(ValueError):
                config.validate()
        config = RobotConfig.default()
        config.buses[0].port = " COM3 "
        config.buses.append(BusConfig("B", "com3"))
        with self.assertRaises(ValueError):
            config.validate()


class ConfigPersistenceTests(unittest.TestCase):
    def test_json_roundtrip_preserves_nondefault_parameters(self):
        config = RobotConfig.default()
        config.buses[0].port = "COM3"
        config.buses[0].checksum = "crc8"
        config.axes[1].direction = -1
        config.axes[1].zero_motor_deg = -723.4
        config.axes[1].min_deg = -12.5
        config.axes[1].max_deg = 14.5
        config.axes[1].max_speed_deg_s = 2.5
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "nested" / "机器人.json"
            config.save(path)
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data, asdict(config))
            self.assertEqual(asdict(RobotConfig.load(path)), asdict(config))
            self.assertFalse(path.with_suffix(".tmp").exists())

    def test_missing_file_loads_valid_defaults(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "missing.json"
            config = RobotConfig.load(path)
            self.assertEqual(asdict(config), asdict(RobotConfig.default()))
            self.assertFalse(path.exists())

    def test_invalid_save_does_not_replace_last_valid_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "robot.json"
            config = RobotConfig.default()
            config.save(path)
            previous = path.read_bytes()
            config.axes[0].ratio = math.nan
            with self.assertRaises(ValueError):
                config.save(path)
            self.assertEqual(path.read_bytes(), previous)

    def test_invalid_json_configuration_is_rejected_on_load(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "robot.json"
            data = asdict(RobotConfig.default())
            data["axes"][0]["ratio"] = 0
            path.write_text(json.dumps(data), encoding="utf-8")
            with self.assertRaises(ValueError):
                RobotConfig.load(path)


if __name__ == "__main__":
    unittest.main()
