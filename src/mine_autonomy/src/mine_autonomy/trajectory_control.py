"""Pure-pursuit control helpers for a planar articulated vehicle."""

import math
from dataclasses import dataclass
from typing import Sequence

from mine_autonomy.route import GEAR_FORWARD, GEAR_REVERSE, RouteWaypoint, normalize_angle


class TrajectoryControlError(ValueError):
    """Raised when safe trajectory-control output cannot be produced."""


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


@dataclass(frozen=True)
class VehiclePose:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class TrajectoryControllerConfig:
    front_length_m: float
    rear_length_m: float
    maximum_articulation_angle_deg: float
    lookahead_minimum_m: float
    lookahead_maximum_m: float
    lookahead_speed_gain_s: float
    goal_tolerance_m: float
    slowdown_distance_m: float
    minimum_tracking_speed_kph: float
    maximum_lateral_error_m: float

    def validate(self):
        numeric = tuple(float(value) for value in self.__dict__.values())
        if not all(math.isfinite(value) for value in numeric):
            raise TrajectoryControlError("controller parameters must be finite")
        if self.front_length_m <= 0.0 or self.rear_length_m <= 0.0:
            raise TrajectoryControlError("articulated-body lengths must be positive")
        if not 0.0 < self.maximum_articulation_angle_deg < 89.0:
            raise TrajectoryControlError(
                "maximum articulation angle must be between 0 and 89 degrees"
            )
        if not 0.0 < self.lookahead_minimum_m <= self.lookahead_maximum_m:
            raise TrajectoryControlError("lookahead limits are invalid")
        if self.lookahead_speed_gain_s < 0.0:
            raise TrajectoryControlError("lookahead speed gain must be non-negative")
        if self.goal_tolerance_m <= 0.0 or self.slowdown_distance_m <= 0.0:
            raise TrajectoryControlError("goal distances must be positive")
        if self.minimum_tracking_speed_kph < 0.0:
            raise TrajectoryControlError("minimum tracking speed must be non-negative")
        if self.maximum_lateral_error_m <= 0.0:
            raise TrajectoryControlError("maximum lateral error must be positive")


@dataclass(frozen=True)
class TrajectoryControlOutput:
    closest_index: int
    target_index: int
    gear: int
    target_speed_kph: float
    lookahead_distance_m: float
    lateral_error_m: float
    heading_error_rad: float
    remaining_distance_m: float
    target_articulation_angle_deg: float
    reached_goal: bool


def articulated_curvature(
    articulation_angle_rad: float, front_length_m: float, rear_length_m: float
) -> float:
    """Rear-body yaw curvature with respect to signed longitudinal distance."""
    angle = float(articulation_angle_rad)
    denominator = float(front_length_m) + float(rear_length_m) * math.cos(angle)
    if denominator <= 0.0:
        raise TrajectoryControlError("articulated geometry has a singular denominator")
    return math.sin(angle) / denominator


def articulation_for_curvature(
    curvature: float,
    front_length_m: float,
    rear_length_m: float,
    maximum_angle_rad: float,
) -> float:
    """Invert the articulated curvature relation with bounded bisection."""
    requested = float(curvature)
    if abs(requested) < 1.0e-12:
        return 0.0
    maximum = abs(float(maximum_angle_rad))
    maximum_curvature = articulated_curvature(
        maximum, front_length_m, rear_length_m
    )
    bounded = clamp(requested, -maximum_curvature, maximum_curvature)
    sign = 1.0 if bounded >= 0.0 else -1.0
    target = abs(bounded)
    low = 0.0
    high = maximum
    for _ in range(60):
        middle = 0.5 * (low + high)
        value = articulated_curvature(middle, front_length_m, rear_length_m)
        if value < target:
            low = middle
        else:
            high = middle
    return sign * 0.5 * (low + high)


class PurePursuitTrajectoryController:
    def __init__(self, config: TrajectoryControllerConfig):
        config.validate()
        self.config = config

    def compute(
        self,
        points: Sequence[RouteWaypoint],
        pose: VehiclePose,
        signed_speed_mps: float,
        loop: bool = False,
        previous_closest_index=None,
    ) -> TrajectoryControlOutput:
        if len(points) < 2:
            raise TrajectoryControlError("trajectory must contain at least two points")
        values = (
            pose.x,
            pose.y,
            pose.yaw,
            signed_speed_mps,
        )
        if not all(math.isfinite(float(value)) for value in values):
            raise TrajectoryControlError("vehicle pose and feedback must be finite")

        closest = self._closest_index(points, pose, previous_closest_index, loop)
        closest_point = points[closest]
        if closest_point.gear not in (GEAR_FORWARD, GEAR_REVERSE):
            raise TrajectoryControlError("trajectory point has an invalid gear")

        motion_yaw = pose.yaw
        direction_sign = 1.0
        if closest_point.gear == GEAR_REVERSE:
            motion_yaw = normalize_angle(motion_yaw + math.pi)
            direction_sign = -1.0

        lookahead = clamp(
            self.config.lookahead_minimum_m
            + self.config.lookahead_speed_gain_s * abs(float(signed_speed_mps)),
            self.config.lookahead_minimum_m,
            self.config.lookahead_maximum_m,
        )
        target = self._target_index(points, closest, lookahead, loop)
        target_point = points[target]
        dx = target_point.x - pose.x
        dy = target_point.y - pose.y
        local_x = math.cos(motion_yaw) * dx + math.sin(motion_yaw) * dy
        local_y = -math.sin(motion_yaw) * dx + math.cos(motion_yaw) * dy
        distance_squared = local_x * local_x + local_y * local_y
        if distance_squared < 1.0e-8:
            motion_curvature = 0.0
        else:
            motion_curvature = 2.0 * local_y / distance_squared

        # With reverse motion, signed longitudinal velocity is negative, so
        # the body-curvature command has the opposite sign of path curvature.
        model_curvature = direction_sign * motion_curvature
        target_angle = articulation_for_curvature(
            model_curvature,
            self.config.front_length_m,
            self.config.rear_length_m,
            math.radians(self.config.maximum_articulation_angle_deg),
        )
        target_angle_deg = math.degrees(target_angle)

        path_motion_yaw = closest_point.yaw
        if closest_point.gear == GEAR_REVERSE:
            path_motion_yaw = normalize_angle(path_motion_yaw + math.pi)
        vehicle_dx = pose.x - closest_point.x
        vehicle_dy = pose.y - closest_point.y
        lateral_error = (
            -math.sin(path_motion_yaw) * vehicle_dx
            + math.cos(path_motion_yaw) * vehicle_dy
        )
        heading_error = normalize_angle(closest_point.yaw - pose.yaw)
        if abs(lateral_error) > self.config.maximum_lateral_error_m:
            raise TrajectoryControlError(
                "lateral error {:.2f} m exceeds {:.2f} m limit".format(
                    lateral_error, self.config.maximum_lateral_error_m
                )
            )

        remaining = self._remaining_distance(points, closest, pose, loop)
        reached_goal = False
        speed = max(0.0, float(closest_point.speed_kph))
        if not loop:
            goal_distance = math.hypot(
                points[-1].x - pose.x, points[-1].y - pose.y
            )
            reached_goal = (
                closest >= len(points) - 2
                and goal_distance <= self.config.goal_tolerance_m
            )
            if reached_goal:
                speed = 0.0
            elif remaining < self.config.slowdown_distance_m:
                scaled = speed * remaining / self.config.slowdown_distance_m
                speed = min(
                    speed,
                    max(self.config.minimum_tracking_speed_kph, scaled),
                )

        return TrajectoryControlOutput(
            closest_index=closest,
            target_index=target,
            gear=closest_point.gear,
            target_speed_kph=speed,
            lookahead_distance_m=lookahead,
            lateral_error_m=lateral_error,
            heading_error_rad=heading_error,
            remaining_distance_m=remaining,
            target_articulation_angle_deg=target_angle_deg,
            reached_goal=reached_goal,
        )

    @staticmethod
    def _closest_index(points, pose, previous, loop):
        if previous is None or loop:
            indices = range(len(points))
        else:
            start = max(0, int(previous) - 3)
            end = min(len(points), int(previous) + 81)
            indices = range(start, end)
        return min(
            indices,
            key=lambda index: (
                (points[index].x - pose.x) ** 2
                + (points[index].y - pose.y) ** 2
            ),
        )

    @staticmethod
    def _target_index(points, closest, lookahead, loop):
        count = len(points)
        index = closest
        travelled = 0.0
        maximum_steps = count if loop else count - closest - 1
        for _ in range(maximum_steps):
            following = (index + 1) % count
            travelled += math.hypot(
                points[following].x - points[index].x,
                points[following].y - points[index].y,
            )
            index = following
            if travelled >= lookahead:
                break
        return index

    @staticmethod
    def _remaining_distance(points, closest, pose, loop):
        if loop:
            return math.inf
        distance = math.hypot(points[closest].x - pose.x, points[closest].y - pose.y)
        for first, second in zip(points[closest:-1], points[closest + 1 :]):
            distance += math.hypot(second.x - first.x, second.y - first.y)
        return distance
