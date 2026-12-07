import unittest
from collections import deque
from unittest.mock import patch

from robot_arm.protocol import Protocol
from robot_arm.transport import SerialTransport, TransportError


class FakeSerial:
    """Scripted port: every write releases its programmed fragmented reply."""
    def __init__(self, replies):
        self.replies = deque(replies)
        self.chunks = deque()
        self.rx = bytearray()
        self.writes = []
        self.is_open = True

    @property
    def in_waiting(self):
        if not self.rx and self.chunks:
            self.rx.extend(self.chunks.popleft())
        return len(self.rx)

    def read(self, count):
        out = bytes(self.rx[:count])
        del self.rx[:count]
        return out

    def write(self, frame):
        self.writes.append(frame)
        if self.replies:
            self.chunks.extend(self.replies.popleft())
        return len(frame)

    def reset_input_buffer(self):
        self.chunks.clear()
        self.rx.clear()

    def close(self):
        self.is_open = False


class TransportTests(unittest.TestCase):
    def make_transport(self, replies, checksum="fixed"):
        fake = FakeSerial(replies)
        transport = SerialTransport("FAKE", 115200, checksum=checksum, timeout=0.012)
        with patch("robot_arm.transport.serial.Serial", return_value=fake):
            transport.open()
        self.addCleanup(transport.close)
        return transport, fake

    def test_split_response_and_embedded_terminator(self):
        # 0x6B can occur in the payload; it is not a frame delimiter.
        t, fake = self.make_transport([[b"\x01\x36", b"\x00\x00\x00\x6b", b"\x00\x6b"]])
        self.assertEqual(t.request(Protocol().read_position(1))["value"], 2739.2)
        self.assertEqual(len(fake.writes), 1)

    def test_glued_async_unrelated_and_correct_ack(self):
        stream = bytes.fromhex("01fd9f6b02fd026b013a036b01fd026b")
        t, _ = self.make_transport([[stream]])
        response = t.request(Protocol().move(1, 10, 10, 100))
        self.assertEqual(response["status"], 2)
        self.assertEqual(len(t.events), 3)
        self.assertTrue(t.events[0]["reached"])

    def test_bad_checksum_and_noise_do_not_match(self):
        t, _ = self.make_transport([[bytes.fromhex("aa88990135010010ff01350000106b")]])
        self.assertEqual(t.request(Protocol().read_speed(1))["value"], 1.6)

    def test_wrong_address_does_not_succeed(self):
        t, fake = self.make_transport([[bytes.fromhex("02f3026b")]])
        with self.assertRaises(TransportError):
            t.request(Protocol().enable(1, True))
        self.assertTrue(t.faulted)
        self.assertEqual(len(fake.writes), 1)

    def test_timeout_never_retries_and_latches_until_reconnect(self):
        t, fake = self.make_transport([[], []])
        with self.assertRaises(TransportError):
            t.request(Protocol().move(1, 10, 10, 100))
        with self.assertRaises(TransportError):
            t.request(Protocol().read_position(1))
        self.assertEqual(len(fake.writes), 1)
        t.send(Protocol().stop(0))
        self.assertEqual(len(fake.writes), 2)

    def test_optional_read_timeout_keeps_other_addresses_usable(self):
        t, fake = self.make_transport([[], [bytes.fromhex("023b036b")]])
        self.assertIsNone(t.request(Protocol().read_ready(3),optional=True))
        self.assertFalse(t.faulted)
        self.assertEqual(t.request(Protocol().read_ready(2),optional=True)["value"],3)
        self.assertEqual(len(fake.writes),2)

    def test_optional_timeout_cannot_be_used_for_motion(self):
        t, fake = self.make_transport([])
        with self.assertRaises(TransportError):
            t.request(Protocol().move(1,10,10,100),optional=True)
        self.assertEqual(fake.writes,[])

    def test_broadcast_only_accepts_address_one_ack(self):
        t, _ = self.make_transport([[bytes.fromhex("02ff026b01ff026b")]])
        self.assertEqual(t.request(Protocol().sync())["address"], 1)

    def test_send_late_ack_is_drained_before_new_transaction(self):
        t, fake = self.make_transport([[bytes.fromhex("01fe026b")], [bytes.fromhex("01feE26b")]])
        t.send(Protocol().stop(0))
        with self.assertRaises(TransportError):
            t.request(Protocol().stop(1))
        self.assertEqual(len(fake.writes), 2)
        self.assertEqual(t.events[0]["status"], 2)

    def test_driver_rejection_and_generic_error(self):
        for frame in ("01fdE26b", "0100ee6b"):
            with self.subTest(frame=frame):
                t, fake = self.make_transport([[bytes.fromhex(frame)]])
                with self.assertRaises(TransportError):
                    t.request(Protocol().move(1, 10, 10, 100))
                self.assertEqual(len(fake.writes), 1)

    def test_crc8_response_and_logging(self):
        p = Protocol("crc8")
        reply = p.packet(bytes.fromhex("01360100001c19"))
        t, _ = self.make_transport([[reply[:4], reply[4:]]], "crc8")
        logs = []
        t.logger = lambda direction, frame: logs.append((direction, frame))
        command = p.read_position(1)
        self.assertEqual(t.request(command)["value"], -719.3)
        self.assertEqual(logs, [("TX", command), ("RX", reply)])

    def test_fragmented_long_frame_must_not_consume_payload_as_ack(self):
        reply = bytes.fromhex(
            "01 43 25 0C 01 FD 02 6B 00 03 30 B5 43 EB "
            "01 00 00 34 2E 00 00 00 01 00 00 34 2E "
            "01 00 00 00 01 00 22 03 03 6B"
        )
        t, _ = self.make_transport([[reply[:8], reply[8:]]])
        self.assertEqual(t.request(Protocol().read_system(1))["voltage"], 0.509)
        self.assertEqual(len(t.events), 0)


if __name__ == "__main__":
    unittest.main()
