"""ZDT X57 V2 standard UART protocol (Rev1.0), distinct from Modbus.

Multi-byte magnitudes are big-endian; negative values use a separate 0/1 sign
byte. Position feedback is always in tenths of a motor degree. The position
command scale must be read from 0x3B bit 7 before real motion is permitted.
"""
from __future__ import annotations

import math
from functools import reduce
from operator import xor


class ProtocolError(Exception):
    """A command or response does not conform to the selected protocol."""


RESPONSE_LENGTHS = {
    0x00: 4, 0x24: 5, 0x35: 6, 0x36: 8, 0x3A: 4, 0x3B: 4,
    0x43: 37, 0xF3: 4, 0xF6: 4, 0xFB: 4, 0xFD: 4, 0xFE: 4, 0xFF: 4,
}
ACTION_FUNCTIONS = frozenset((0xF3, 0xF6, 0xFB, 0xFD, 0xFE, 0xFF))


def _crc8_table_entry(value: int) -> int:
    # Reflected polynomial 0x8C reproduces the table printed on pp. 59-60.
    for _ in range(8):
        value = (value >> 1) ^ (0x8C if value & 1 else 0)
    return value


CRC8_TABLE = tuple(_crc8_table_entry(i) for i in range(256))


class Protocol:
    def __init__(self, checksum: str = "fixed"):
        if checksum not in ("fixed", "xor", "crc8"):
            raise ProtocolError("校验方式必须是 fixed、xor 或 crc8")
        self.checksum = checksum

    @staticmethod
    def _address(address: int) -> int:
        if isinstance(address, bool) or not isinstance(address, int) or not 0 <= address <= 255:
            raise ProtocolError("驱动地址必须是 0–255 的整数")
        return address

    @staticmethod
    def _number(value: float, scale: int, size: int, name: str) -> bytes:
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
            raise ProtocolError(f"{name}必须是有限数值")
        if value < 0:
            raise ProtocolError(f"{name}不能为负数")
        scaled = math.floor(value * scale + 0.5)
        if scaled > (1 << (8 * size)) - 1:
            raise ProtocolError(f"{name}超出协议范围")
        return scaled.to_bytes(size, "big")

    def checksum_byte(self, data: bytes) -> int:
        if not data:
            raise ProtocolError("校验数据不能为空")
        if self.checksum == "fixed":
            return 0x6B
        if self.checksum == "xor":
            return reduce(xor, data)
        # The vendor initializes with p[0], NOT table[p[0]] or zero.
        value = data[0]
        for byte in data[1:]:
            value = CRC8_TABLE[value ^ byte]
        return value

    def packet(self, data: bytes) -> bytes:
        data = bytes(data)
        return data + bytes((self.checksum_byte(data),))

    def validate_checksum(self, frame: bytes) -> None:
        if len(frame) < 3 or self.checksum_byte(frame[:-1]) != frame[-1]:
            raise ProtocolError("数据帧校验失败")

    def _query(self, addr: int, function: int, auxiliary: int | None = None) -> bytes:
        data = bytes((self._address(addr), function))
        if auxiliary is not None:
            data += bytes((auxiliary,))
        return self.packet(data)

    def read_position(self, addr: int) -> bytes:
        return self._query(addr, 0x36)

    def read_speed(self, addr: int) -> bytes:
        return self._query(addr, 0x35)

    def read_status(self, addr: int) -> bytes:
        return self._query(addr, 0x3A)

    def read_ready(self, addr: int) -> bytes:
        return self._query(addr, 0x3B)

    def read_voltage(self, addr: int) -> bytes:
        return self._query(addr, 0x24)

    def read_system(self, addr: int) -> bytes:
        return self._query(addr, 0x43, 0x7A)

    def enable(self, addr: int, enabled: bool) -> bytes:
        if not isinstance(enabled, bool):
            raise ProtocolError("使能状态必须是布尔值")
        return self.packet(bytes((self._address(addr), 0xF3, 0xAB, int(enabled), 0)))

    def move(self, addr: int, motor_deg: float, rpm: float, accel_rpm_s: float,
             decel_rpm_s: float | None = None, absolute: bool = True,
             sync: bool = False, position_scale: int = 10) -> bytes:
        if position_scale not in (10, 100):
            raise ProtocolError("位置发送倍率只能为 10 或 100，需读取 0x3B bit7")
        if isinstance(motor_deg, bool) or not isinstance(motor_deg, (int, float)) or not math.isfinite(motor_deg):
            raise ProtocolError("位置必须是有限数值")
        if not isinstance(absolute, bool) or not isinstance(sync, bool):
            raise ProtocolError("位置模式及同步标志必须是布尔值")
        if rpm <= 0 or accel_rpm_s <= 0 or (decel_rpm_s is not None and decel_rpm_s <= 0):
            raise ProtocolError("位置运动的速度和加减速度必须大于 0")
        decel = accel_rpm_s if decel_rpm_s is None else decel_rpm_s
        data = bytes((self._address(addr), 0xFD, int(motor_deg < 0)))
        data += self._number(accel_rpm_s, 1, 2, "加速度")
        data += self._number(decel, 1, 2, "减速度")
        data += self._number(rpm, 10, 2, "转速")
        data += self._number(abs(motor_deg), position_scale, 4, "位置")
        data += bytes((int(absolute), int(sync)))
        return self.packet(data)

    def velocity(self, addr: int, rpm: float, accel_rpm_s: float, sync: bool = False) -> bytes:
        if isinstance(rpm, bool) or not isinstance(rpm, (int, float)) or not math.isfinite(rpm):
            raise ProtocolError("转速必须是有限数值")
        if accel_rpm_s <= 0 or not isinstance(sync, bool):
            raise ProtocolError("速度斜率必须大于 0，同步标志必须是布尔值")
        data = bytes((self._address(addr), 0xF6, int(rpm < 0)))
        data += self._number(accel_rpm_s, 1, 2, "速度斜率")
        data += self._number(abs(rpm), 10, 2, "转速") + bytes((int(sync),))
        return self.packet(data)

    def stop(self, addr: int) -> bytes:
        return self.packet(bytes((self._address(addr), 0xFE, 0x98, 0)))

    def sync(self, addr: int = 0) -> bytes:
        return self._query(addr, 0xFF, 0x66)

    @staticmethod
    def response_length(function: int) -> int:
        try:
            return RESPONSE_LENGTHS[function]
        except KeyError as exc:
            raise ProtocolError(f"不支持的响应功能码 0x{function:02X}") from exc

    @staticmethod
    def _signed(data: bytes, scale: int) -> float:
        if data[0] not in (0, 1):
            raise ProtocolError("符号字节必须为 00 或 01")
        value = int.from_bytes(data[1:], "big") / scale
        return -value if data[0] else value

    def parse(self, frame: bytes) -> dict:
        frame = bytes(frame)
        self.validate_checksum(frame)
        address, function = frame[:2]
        if len(frame) != self.response_length(function):
            raise ProtocolError("响应帧长度与功能码不一致")
        result = {"address": address, "function": function, "raw": frame}
        payload = frame[2:-1]
        if function in ACTION_FUNCTIONS or function == 0:
            if payload[0] not in (0x02, 0xE2, 0xEE, 0x9F):
                raise ProtocolError("未知动作响应状态")
            if payload[0] == 0x9F and function not in (0xFB, 0xFD):
                raise ProtocolError("到位通知只能使用 FB/FD 功能码")
            result.update(status=payload[0], reached=payload[0] == 0x9F,
                          error=function == 0 or payload[0] in (0xE2, 0xEE))
        elif function == 0x36:
            result["value"] = self._signed(payload, 10)
        elif function == 0x35:
            result["value"] = self._signed(payload, 10)
        elif function == 0x24:
            result["value"] = int.from_bytes(payload, "big") / 1000
        elif function == 0x3A:
            result.update(value=payload[0], status=payload[0])
        elif function == 0x3B:
            result.update(value=payload[0], ready=payload[0],
                          position_scale=100 if payload[0] & 0x80 else 10)
        elif function == 0x43:
            # Vendor sample says 0x27; prose and actual field count say 0x25.
            # Both known markers are accepted, but the actual layout is 37 bytes.
            if payload[0] not in (0x25, 0x27) or payload[1] != 12:
                raise ProtocolError("系统状态布局与 Rev1.0 文档不一致")
            result.update(
                voltage=int.from_bytes(frame[4:6], "big") / 1000,
                bus_current_ma=int.from_bytes(frame[6:8], "big"),
                phase_current_ma=int.from_bytes(frame[8:10], "big"),
                encoder_raw=int.from_bytes(frame[10:12], "big"),
                encoder_calibrated=int.from_bytes(frame[12:14], "big"),
                target_position=self._signed(frame[14:19], 10),
                speed=self._signed(frame[19:22], 10),
                position=self._signed(frame[22:27], 10),
                position_error=self._signed(frame[27:32], 100),
                temperature=self._signed(frame[32:34], 1),
                ready=frame[34], status=frame[35],
                position_scale=100 if frame[34] & 0x80 else 10,
                declared_length=payload[0],
            )
        return result
