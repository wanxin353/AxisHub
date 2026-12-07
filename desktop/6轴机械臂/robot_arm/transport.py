"""Serialized UART transactions with bounded waits and no automatic retries."""
from __future__ import annotations

from collections import deque
from threading import RLock
from time import monotonic, sleep
from typing import Callable

import serial

from .protocol import Protocol, ProtocolError, RESPONSE_LENGTHS


class TransportError(OSError):
    """Serial I/O, response validation, driver rejection, or timeout."""


class SerialTransport:
    def __init__(self, port: str, baudrate: int, checksum: str = "fixed",
                 timeout: float = 0.15, logger: Callable[[str, bytes], None] | None = None):
        if not port or not isinstance(baudrate, int) or baudrate <= 0:
            raise TransportError("请选择串口和有效波特率")
        if timeout <= 0:
            raise TransportError("串口超时必须大于 0")
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.protocol = Protocol(checksum)
        self.logger = logger
        self.events = deque(maxlen=128)
        self._serial = None
        self._buffer = bytearray()
        self._lock = RLock()
        self._unconfirmed_send = False
        self.faulted = False

    @property
    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def open(self) -> None:
        with self._lock:
            if self.is_open:
                return
            try:
                # Poll nonblocking reads against our own end-to-end deadline.
                self._serial = serial.Serial(
                    port=self.port, baudrate=self.baudrate, bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                    timeout=0, write_timeout=self.timeout,
                    xonxoff=False, rtscts=False, dsrdtr=False,
                )
                self._serial.reset_input_buffer()
                self._buffer.clear()
                self.events.clear()
                self.faulted = False
                self._unconfirmed_send = False
            except (serial.SerialException, OSError, ValueError) as exc:
                self._serial = None
                raise TransportError(f"打开串口 {self.port} 失败：{exc}") from exc

    def close(self) -> None:
        with self._lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                finally:
                    self._serial = None
                    self._buffer.clear()

    def _log(self, direction: str, frame: bytes) -> None:
        if self.logger is not None:
            # Logging must not turn a completed write into an apparent failure.
            try:
                self.logger(direction, bytes(frame))
            except Exception:
                pass

    def _write(self, frame: bytes) -> None:
        if not self.is_open:
            raise TransportError("串口未连接")
        self.protocol.validate_checksum(frame)
        try:
            written = self._serial.write(frame)
            if written != len(frame):
                self.faulted = True
                raise TransportError("串口仅写入部分命令，执行结果未知")
            self._log("TX", frame)
        except (serial.SerialException, OSError) as exc:
            self.faulted = True
            raise TransportError(f"串口发送失败：{exc}") from exc

    def _read_available(self) -> None:
        try:
            count = self._serial.in_waiting
            if count:
                self._buffer.extend(self._serial.read(min(count, 4096)))
                # Prevent unbounded growth if a wrong port streams arbitrary data.
                if len(self._buffer) > 8192:
                    del self._buffer[:-4096]
        except (serial.SerialException, OSError) as exc:
            self.faulted = True
            raise TransportError(f"串口读取失败：{exc}") from exc

    def _next_frame(self) -> dict | None:
        # Preserve an incomplete recognized frame; its payload may itself contain
        # bytes which resemble a short ACK. Sliding into that payload would consume
        # part of the response. Only slide past unknown headers or invalid frames.
        while len(self._buffer) >= 2:
            function = self._buffer[1]
            length = RESPONSE_LENGTHS.get(function)
            if length is None:
                del self._buffer[0]
                continue
            if len(self._buffer) < length:
                return None
            candidate = bytes(self._buffer[:length])
            try:
                result = self.protocol.parse(candidate)
            except ProtocolError:
                del self._buffer[0]
                continue
            del self._buffer[:length]
            self._log("RX", candidate)
            return result
        return None

    def _drain(self, wait_for_late_reply: bool = False) -> None:
        deadline = monotonic() + (self.timeout if wait_for_late_reply else 0)
        while True:
            self._read_available()
            while (result := self._next_frame()) is not None:
                self.events.append(result)
            if monotonic() >= deadline:
                # Remaining fragments predate the next request and cannot be used
                # as a response to it. No input-buffer clearing occurs mid-request.
                self._buffer.clear()
                return
            sleep(0.001)

    def send(self, frame: bytes) -> None:
        """Write without waiting (broadcast synchronization / best-effort stop).

        A subsequent request drains late ACKs for one timeout interval first.
        The caller may still send a stop after a request timeout.
        """
        with self._lock:
            self._write(bytes(frame))
            self._unconfirmed_send = True

    def request(self, frame: bytes, *, optional: bool = False) -> dict | None:
        frame = bytes(frame)
        if optional and frame[1] not in (0x24,0x35,0x36,0x3A,0x3B):
            raise TransportError("只有只读状态查询允许缺席设备超时")
        with self._lock:
            if self.faulted:
                raise TransportError("上次通讯结果未知，请断开并重新连接；可继续发送停止命令")
            if not self.is_open:
                raise TransportError("串口未连接")
            self.protocol.validate_checksum(frame)
            self._drain(self._unconfirmed_send)
            self._unconfirmed_send = False
            self._write(frame)
            expected_address = frame[0] if frame[0] else 1
            expected_function = frame[1]
            deadline = monotonic() + self.timeout
            while monotonic() < deadline:
                self._read_available()
                while (result := self._next_frame()) is not None:
                    if result.get("reached"):
                        self.events.append(result)
                        continue
                    if result["address"] != expected_address:
                        self.events.append(result)
                        continue
                    if result["function"] not in (expected_function, 0):
                        self.events.append(result)
                        continue
                    if result.get("error"):
                        raise TransportError(
                            f"驱动 {expected_address} 拒绝命令 0x{expected_function:02X}，"
                            f"状态 0x{result['status']:02X}"
                        )
                    return result
                sleep(0.001)
            # Without a sequence number a late same-function ACK is ambiguous.
            # Latch the fault rather than automatically retry or trust a later ACK.
            if optional:
                self._buffer.clear()
                return None
            self.faulted = True
            raise TransportError(
                f"串口 {self.port} 地址 {expected_address} 功能 0x{expected_function:02X} "
                "响应超时；命令可能已执行，未自动重发"
            )
