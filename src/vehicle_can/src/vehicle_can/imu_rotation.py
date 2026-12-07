"""Rotate gyro measurements and their covariance into the vehicle axes.

The returned copy is for gyro-only consumers: acceleration, orientation and
header remain untouched. Translation does not affect angular velocity.
"""

import copy
import math


def rotate_angular_velocity(message, quaternion):
    """Apply the target-from-source TF quaternion to gyro and covariance."""
    x, y, z, w = (float(quaternion.x), float(quaternion.y),
                  float(quaternion.z), float(quaternion.w))
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid IMU transform quaternion")
    x, y, z, w = (value / norm for value in (x, y, z, w))
    rotation = (
        (1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)),
        (2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)),
        (2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)),
    )
    result = copy.deepcopy(message)
    gyro = message.angular_velocity
    source = (gyro.x, gyro.y, gyro.z)
    values = [sum(row[i] * source[i] for i in range(3)) for row in rotation]
    if not all(math.isfinite(value) for value in values):
        raise ValueError("IMU angular velocity is not finite")
    result.angular_velocity.x, result.angular_velocity.y, result.angular_velocity.z = values
    covariance = message.angular_velocity_covariance
    if covariance[0] != -1:
        result.angular_velocity_covariance = [
            sum(rotation[row][i] * covariance[3*i + j] * rotation[col][j]
                for i in range(3) for j in range(3))
            for row in range(3) for col in range(3)
        ]
    return result
