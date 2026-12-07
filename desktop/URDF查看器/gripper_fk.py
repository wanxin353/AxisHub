"""六个关节角（度） -> base_link 中的工具点（毫米）。"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
MODEL = HERE.parent / "建模/urdf/local_mvtaraxs_45evz2_urdf_stl/robot.urdf"


def rotation(axis, angle):
    x, y, z = np.asarray(axis) / np.linalg.norm(axis)
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle)*skew + (1-math.cos(angle))*(skew @ skew)


def transform_base_tcp(angles, tcp_mm=None):
    """返回基座到工具的 4×4 齐次矩阵，平移单位为 mm。"""
    if len(angles) != 6 or not all(map(math.isfinite, angles)):
        raise ValueError("需要六个有限的角度值")
    if tcp_mm is None:
        tcp_mm = json.loads((HERE / "gripper_tcp.json").read_text(encoding="utf-8-sig"))["offset_mm"]
    if len(tcp_mm) != 3 or not all(map(math.isfinite, tcp_mm)):
        raise ValueError("工具偏移需要三个有限数值")
    joints = {j.get("name"): j for j in ET.parse(MODEL).getroot().findall("joint")}
    base_to_link = np.eye(4)
    parent = "base_link"
    for i, deg in enumerate(angles, 1):
        joint = joints[f"J{i}_joint"]
        if joint.find("parent").get("link") != parent:
            raise ValueError("关节链与预期不同")
        origin = joint.find("origin")
        xyz = np.array(list(map(float, origin.get("xyz").split())))
        roll, pitch, yaw = map(float, origin.get("rpy").split())
        axis = list(map(float, joint.find("axis").get("xyz").split()))
        # 固定安装变换与绕关节局部轴的运动变换，均使用列向量约定。
        mounting = np.eye(4)
        mounting[:3, 3] = xyz * 1000
        mounting[:3, :3] = (rotation([0, 0, 1], yaw)
                            @ rotation([0, 1, 0], pitch)
                            @ rotation([1, 0, 0], roll))
        joint_rotation = np.eye(4)
        joint_rotation[:3, :3] = rotation(axis, math.radians(deg))
        base_to_link = base_to_link @ mounting @ joint_rotation
        parent = joint.find("child").get("link")
    flange_to_tcp = np.eye(4)
    flange_to_tcp[:3, 3] = tcp_mm
    return base_to_link @ flange_to_tcp


def position_mm(angles, tcp_mm=None):
    transform = transform_base_tcp(angles, tcp_mm)
    return transform[:3, 3].tolist()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angles", nargs=6, type=float, metavar="DEG")
    result = position_mm(parser.parse_args().angles)
    print(json.dumps(dict(zip(("X_mm","Y_mm","Z_mm"), (round(v, 4) for v in result)))))
