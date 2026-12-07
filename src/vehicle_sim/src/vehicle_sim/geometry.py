"""Simulation truth derived from the same mechanical definition as the TF tree."""
import json
import math
from dataclasses import dataclass
import xml.etree.ElementTree as ET

import numpy as np
from tf.transformations import quaternion_matrix, quaternion_from_euler, euler_from_matrix
from vehicle_tf.config import load_config


def matrix(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    value = quaternion_matrix(quaternion_from_euler(*rpy))
    value[:3, 3] = xyz
    return value


def sdf_pose(value):
    return " ".join("%.15g" % v for v in tuple(value[:3, 3]) + tuple(euler_from_matrix(value)))


@dataclass
class Geometry:
    front_hinge: np.ndarray
    rear_axle: np.ndarray
    front_sensor: np.ndarray
    rear_sensor: np.ndarray
    front_length: float
    rear_length: float
    angle_sign: float
    angle_offset_deg: float

    def rear_from_front(self, angle_rad):
        return self.front_hinge.dot(matrix(rpy=(0, 0, angle_rad))).dot(self.rear_axle)


def load_geometry(path):
    config = load_config(path)
    root = ET.fromstring(config.robot_description)

    def origin(name):
        element = root.find("joint[@name='%s']/origin" % name)
        return matrix(tuple(map(float, element.get("xyz").split())),
                      tuple(map(float, element.get("rpy").split())))

    front = origin("front_axle_to_articulation")
    rear = origin("articulation_to_rear_axle")
    # This ideal planar plant deliberately rejects unsupported 3-D mechanisms.
    for value in (front, rear):
        if not np.allclose(value[:3, :3], np.eye(3)) or not np.allclose(value[1:3, 3], 0):
            raise ValueError("Simulator requires collinear, level front/hinge/rear geometry")
    axis = root.find("joint[@name='articulation_joint']/axis").get("xyz")
    if not np.allclose(tuple(map(float, axis.split())), (0, 0, 1)):
        raise ValueError("Simulator requires a vertical articulation axis")
    if front[0, 3] >= 0 or rear[0, 3] >= 0:
        raise ValueError("Simulator requires hinge behind front axle and rear axle behind hinge")
    return Geometry(front, rear, origin("front_axle_to_front_lidar"),
                    origin("rear_axle_to_lidar"), float(-front[0, 3]), float(-rear[0, 3]),
                    config.articulation_sign, config.articulation_offset_deg)


def load_internal_geometry(path):
    with open(path, encoding="utf-8") as stream:
        data = json.load(stream)
    values = []
    for section, key in (("lidar_intrinsics", "lidar_to_sensor_transform"),
                         ("imu_intrinsics", "imu_to_sensor_transform")):
        value = np.array(data[section][key], dtype=float).reshape(4, 4)
        value[:3, 3] /= 1000.0  # Ouster metadata translation is millimetres.
        if not np.all(np.isfinite(value)) or not np.allclose(value[:3, :3].T.dot(value[:3, :3]), np.eye(3)):
            raise ValueError("Invalid Ouster internal transform")
        values.append(value)
    return tuple(values)


def front_yaw_rate(speed, angle, angle_rate, front_length, rear_length):
    """No-side-slip planar articulation, state at FRONT axle, rear yaw=front+angle."""
    return (-speed * math.sin(angle) - rear_length * angle_rate) / (
        rear_length + front_length * math.cos(angle))
