import unittest

from robot_arm.protocol import CRC8_TABLE, Protocol, ProtocolError


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.p = Protocol()

    def test_vendor_enable_and_stop_examples(self):
        self.assertEqual(self.p.enable(1, True).hex(), "01f3ab01006b")
        self.assertEqual(self.p.enable(1, False).hex(), "01f3ab00006b")
        self.assertEqual(self.p.stop(1).hex(), "01fe98006b")
        self.assertEqual(self.p.sync().hex(), "00ff666b")

    def test_vendor_trapezoid_example(self):
        # Printed p.38: -3600.0 deg, 511/506 RPM/s, 1000 RPM, relative.
        self.assertEqual(
            self.p.move(1, -3600, 1000, 511, 506, absolute=False).hex(),
            "01fd0101ff01fa271000008ca000006b",
        )

    def test_vendor_velocity_example(self):
        self.assertEqual(self.p.velocity(1, -2000, 1000).hex(), "01f60103e84e20006b")

    def test_high_precision_changes_only_command_position(self):
        command = self.p.move(2, 360, 20, 100, position_scale=100, sync=True)
        self.assertEqual(int.from_bytes(command[9:13], "big"), 36000)
        self.assertEqual(command[13:15], b"\x01\x01")
        # S_PosTDP does not change the scale of the 0x36 response.
        self.assertEqual(self.p.parse(bytes.fromhex("01360100001c196b"))["value"], -719.3)
        self.assertEqual(self.p.parse(bytes.fromhex("013b836b"))["position_scale"], 100)
        self.assertEqual(self.p.parse(bytes.fromhex("013b036b"))["position_scale"], 10)

    def test_vendor_feedback_examples(self):
        self.assertEqual(self.p.parse(bytes.fromhex("0135014e206b"))["value"], -2000)
        self.assertEqual(self.p.parse(bytes.fromhex("01245c6a6b"))["value"], 23.658)
        self.assertEqual(self.p.parse(bytes.fromhex("013a0b6b"))["status"], 11)
        self.assertTrue(self.p.parse(bytes.fromhex("01fd9f6b"))["reached"])
        self.assertTrue(self.p.parse(bytes.fromhex("0100ee6b"))["error"])

    def test_checksum_modes_match_vendor_algorithms(self):
        self.assertEqual(Protocol("xor").read_position(1), bytes.fromhex("013637"))
        self.assertEqual(Protocol("crc8").read_position(1), bytes.fromhex("01363d"))
        self.assertEqual(CRC8_TABLE[:8], (0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83))
        for mode in ("xor", "crc8"):
            p = Protocol(mode)
            frame = p.packet(bytes.fromhex("01360100001c19"))
            self.assertEqual(p.parse(frame)["value"], -719.3)
            with self.assertRaises(ProtocolError):
                p.parse(frame[:-1] + bytes((frame[-1] ^ 1,)))

    def test_system_sample_offsets_and_document_length_typo(self):
        frame = bytes.fromhex(
            "01 43 27 0C 5C 67 00 00 00 03 30 B5 43 EB "
            "01 00 00 34 2E 00 00 00 01 00 00 34 2E "
            "01 00 00 00 01 00 22 03 03 6B"
        )
        self.assertEqual(len(frame), 37)
        result = self.p.parse(frame)
        self.assertEqual(result["voltage"], 23.655)
        self.assertEqual(result["target_position"], -1335.8)
        self.assertEqual(result["position"], -1335.8)
        self.assertEqual(result["speed"], 0)
        self.assertEqual(result["position_error"], -0.01)
        self.assertEqual(result["temperature"], 34)
        self.assertEqual(result["ready"], 3)
        self.assertEqual(result["status"], 3)
        corrected = frame[:2] + b"\x25" + frame[3:]
        self.assertEqual(self.p.parse(corrected)["position"], -1335.8)

    def test_reject_invalid_data_before_motion(self):
        for deg in (float("nan"), float("inf"), -float("inf"), 2**32):
            with self.subTest(deg=deg), self.assertRaises(ProtocolError):
                self.p.move(1, deg, 10, 100)
        for addr in (-1, 256, 1.2, True):
            with self.subTest(addr=addr), self.assertRaises(ProtocolError):
                self.p.read_position(addr)
        for kwargs in ({"rpm": 7000}, {"accel_rpm_s": 70000}, {"rpm": 0}, {"position_scale": 1}):
            values = dict(addr=1, motor_deg=10, rpm=10, accel_rpm_s=100)
            values.update(kwargs)
            with self.subTest(kwargs=kwargs), self.assertRaises(ProtocolError):
                self.p.move(**values)
        for frame in ("013602000000006b", "01360100006b", "0136010000000000"):
            with self.subTest(frame=frame), self.assertRaises(ProtocolError):
                self.p.parse(bytes.fromhex(frame))


if __name__ == "__main__":
    unittest.main()
