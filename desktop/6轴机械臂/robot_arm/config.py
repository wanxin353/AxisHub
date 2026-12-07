from __future__ import annotations

import json
import math
import os
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path


ROOT = Path(sys.executable).parent if getattr(sys, "frozen", False) else Path(__file__).resolve().parent.parent


@dataclass
class BusConfig:
    name: str
    port: str = ""
    baudrate: int = 115200
    checksum: str = "fixed"


@dataclass
class AxisConfig:
    name: str
    address: int
    bus: str
    ratio: float
    direction: int = 1
    zero_motor_deg: float = 0.0
    min_deg: float = -30.0
    max_deg: float = 30.0
    max_speed_deg_s: float = 5.0
    max_accel_deg_s2: float = 10.0
    max_motor_rpm: float = 300.0

    def to_motor(self, joint_deg: float) -> float:
        return self.zero_motor_deg + self.direction * joint_deg * self.ratio

    def to_joint(self, motor_deg: float) -> float:
        return self.direction * (motor_deg - self.zero_motor_deg) / self.ratio

    def motor_rpm(self, joint_speed: float) -> float:
        return abs(joint_speed) * self.ratio / 6.0

    def motor_acceleration(self) -> float:
        return self.max_accel_deg_s2 * self.ratio / 6.0

    def validate_target(self, target: float, speed: float) -> None:
        if not math.isfinite(target) or not self.min_deg <= target <= self.max_deg:
            raise ValueError(f"{self.name} 目标超出软限位 [{self.min_deg:g}, {self.max_deg:g}]°")
        if not math.isfinite(speed) or not 0 < speed <= self.max_speed_deg_s:
            raise ValueError(f"{self.name} 速度必须在 (0, {self.max_speed_deg_s:g}] °/s")
        if self.motor_rpm(speed) > self.max_motor_rpm:
            raise ValueError(f"{self.name} 换算后电机转速超过 {self.max_motor_rpm:g} RPM")


@dataclass
class RobotConfig:
    buses: list[BusConfig] = field(default_factory=list)
    axes: list[AxisConfig] = field(default_factory=list)

    @classmethod
    def default(cls) -> "RobotConfig":
        return cls([BusConfig("A")], [
            AxisConfig(f"J{i+1}", i+1, "A", ratio)
            for i, ratio in enumerate([10, 100, 50, 50, 25, 10])
        ])

    def validate(self) -> None:
        if len(self.axes) != 6 or len(self.buses) != 1:
            raise ValueError("必须配置 6 个关节和唯一 1 路串口")
        names = [b.name for b in self.buses]
        if len(set(names)) != len(names) or any(not n for n in names):
            raise ValueError("串口组名称必须非空且唯一")
        ports = [b.port.strip().upper() for b in self.buses if b.port.strip()]
        if len(set(ports)) != len(ports):
            raise ValueError("不同串口组不能使用相同 COM 口")
        used = set()
        for b in self.buses:
            if b.checksum not in ("fixed", "xor", "crc8") or b.baudrate not in (9600,19200,25000,38400,57600,115200,256000,512000,921600):
                raise ValueError("不支持的波特率或校验方式")
        for a in self.axes:
            if a.bus not in names or type(a.address) is not int or not 1 <= a.address <= 255:
                raise ValueError(f"{a.name} 的串口组或地址无效")
            if (a.bus,a.address) in used:
                raise ValueError("同一串口组内的驱动器地址不能重复")
            used.add((a.bus,a.address))
            if a.direction not in (-1,1):
                raise ValueError("关节方向只能为 +1 或 -1")
            vals = [a.ratio,a.zero_motor_deg,a.min_deg,a.max_deg,a.max_speed_deg_s,a.max_accel_deg_s2,a.max_motor_rpm]
            if not all(math.isfinite(v) for v in vals):
                raise ValueError("关节参数必须为有限数值")
            if a.ratio <= 0 or not a.min_deg < a.max_deg or not a.min_deg <= 0 <= a.max_deg:
                raise ValueError("减速比必须大于零；软限位必须包含零点")
            if min(a.max_speed_deg_s,a.max_accel_deg_s2,a.max_motor_rpm) <= 0 or a.max_motor_rpm > 3000:
                raise ValueError("速度和加速度必须大于零；电机转速上限不得超过 3000 RPM")
            if a.motor_acceleration() > 65535:
                raise ValueError("加速度超出协议范围")

    def save(self, path: Path | str | None = None) -> None:
        self.validate()
        p = Path(path) if path else ROOT / "config" / "robot.json"
        p.parent.mkdir(parents=True,exist_ok=True)
        tmp = p.with_suffix(".tmp")
        tmp.write_text(json.dumps(asdict(self),ensure_ascii=False,indent=2),encoding="utf-8")
        os.replace(tmp,p)

    @classmethod
    def load(cls, path: Path | str | None = None) -> "RobotConfig":
        p = Path(path) if path else ROOT / "config" / "robot.json"
        if not p.exists():
            config = cls.default()
        else:
            data = json.loads(p.read_text(encoding="utf-8"))
            config = cls([BusConfig(**b) for b in data["buses"]], [AxisConfig(**a) for a in data["axes"]])
        config.validate()
        return config
