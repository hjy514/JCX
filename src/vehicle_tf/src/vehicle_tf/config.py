"""Validate the shared perception/localization vehicle TF model."""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass


@dataclass(frozen=True)
class RearTfConfig:
    robot_description: str
    articulation_sign: float
    articulation_offset_deg: float
    joint_name: str = "articulation_joint"

    def joint_position(self, angle_deg):
        angle = float(angle_deg)
        if not math.isfinite(angle):
            raise ValueError("Articulation angle must be finite")
        return math.radians(self.articulation_sign * angle
                            + self.articulation_offset_deg)


def _vector(text, label):
    try:
        values = tuple(float(value) for value in text.split())
    except (ValueError, AttributeError) as error:
        raise ValueError("Invalid " + label) from error
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise ValueError(label + " must contain three finite numbers")
    return values


def parse_config(xml):
    root = ET.fromstring(xml)
    if root.tag != "robot":
        raise ValueError("Expected a URDF robot element")
    if root.get("calibration_ready") != "true":
        raise ValueError(
            "后雷达外参尚未填写：请在 rear_lidar.urdf 填写三段固定外参、"
            "确认 articulation_sign 后，将 calibration_ready 设为 true。"
        )
    try:
        sign = float(root.attrib["articulation_sign"])
        offset = float(root.attrib["articulation_offset_deg"])
    except (KeyError, ValueError) as error:
        raise ValueError("Set articulation_sign to +1 or -1 and a finite offset") from error
    if sign not in (-1.0, 1.0) or not math.isfinite(offset):
        raise ValueError("Set articulation_sign to +1 or -1 and a finite offset")
    expected = {
        "front_axle_to_front_lidar": ("base_link", "front_os_sensor", "fixed"),
        "front_axle_to_articulation": ("base_link", "articulation_front", "fixed"),
        "articulation_joint": ("articulation_front", "articulation_rear", "continuous"),
        "articulation_to_rear_axle": ("articulation_rear", "rear_axle", "fixed"),
        "rear_axle_to_lidar": ("rear_axle", "rear_os_sensor", "fixed"),
    }
    joints = root.findall("joint")
    if len(joints) != len(expected) or {j.get("name") for j in joints} != set(expected):
        raise ValueError("URDF must contain exactly the five vehicle/sensor joints")
    links = [link.get("name") for link in root.findall("link")]
    expected_links = {"base_link", "front_os_sensor", "articulation_front", "articulation_rear",
                      "rear_axle", "rear_os_sensor"}
    if len(links) != len(expected_links) or set(links) != expected_links:
        raise ValueError("URDF must define only the six vehicle/sensor links")
    for joint in joints:
        parent, child, kind = expected[joint.get("name")]
        if (joint.get("type") != kind or joint.find("parent") is None
                or joint.find("child") is None
                or joint.find("parent").get("link") != parent
                or joint.find("child").get("link") != child):
            raise ValueError("Invalid connection for " + joint.get("name"))
        origin = joint.find("origin")
        if origin is None:
            raise ValueError("Missing origin for " + joint.get("name"))
        _vector(origin.get("xyz"), joint.get("name") + " xyz")
        _vector(origin.get("rpy"), joint.get("name") + " rpy")
        if kind == "continuous":
            axis = joint.find("axis")
            if axis is None:
                raise ValueError("Missing articulation axis")
            values = _vector(axis.get("xyz"), "articulation axis")
            if sum(v*v for v in values) < 1e-12:
                raise ValueError("Articulation axis must be nonzero")
    for key in ("calibration_ready", "articulation_sign", "articulation_offset_deg"):
        root.attrib.pop(key)
    return RearTfConfig(ET.tostring(root, encoding="unicode"), sign, offset)


def load_config(path):
    with open(path, encoding="utf-8") as stream:
        return parse_config(stream.read())
