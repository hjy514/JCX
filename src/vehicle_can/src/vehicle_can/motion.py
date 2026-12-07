"""Small vehicle-motion conversions that do not depend on ROS."""

import math
from dataclasses import dataclass


VALID_TRAVEL_DIRECTIONS = ("N", "F", "R")


def signed_speed_mps(speed_kph, travel_direction):
    """Convert unsigned vehicle speed to base_link forward velocity.

    F is positive x, R is negative x, and N is zero.  An invalid direction
    raises ValueError so callers do not accidentally feed ambiguous motion
    into localization.
    """
    direction = str(travel_direction)
    speed_mps = float(speed_kph) / 3.6
    if direction == "F":
        return speed_mps
    if direction == "R":
        return -speed_mps
    if direction == "N":
        return 0.0
    raise ValueError("invalid travel direction: {!r}".format(direction))


def normalize_angle(angle):
    """Normalize an angle to [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class PlanarPose:
    """Vehicle pose in a local two-dimensional odometry frame."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


class PlanarIntegrator:
    """Integrate longitudinal velocity and yaw rate with midpoint integration."""

    def __init__(self):
        self.pose = PlanarPose()

    def reset(self):
        self.pose = PlanarPose()

    def step(self, linear_velocity, yaw_rate, dt):
        dt = float(dt)
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError("dt must be a finite non-negative number")
        velocity = float(linear_velocity)
        angular_velocity = float(yaw_rate)
        if not math.isfinite(velocity) or not math.isfinite(angular_velocity):
            raise ValueError("velocity and yaw rate must be finite")

        middle_yaw = self.pose.yaw + 0.5 * angular_velocity * dt
        self.pose.x += velocity * math.cos(middle_yaw) * dt
        self.pose.y += velocity * math.sin(middle_yaw) * dt
        self.pose.yaw = normalize_angle(
            self.pose.yaw + angular_velocity * dt
        )
        return self.pose
