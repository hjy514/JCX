"""Absolute-encoder conversion and articulated steering position control."""

from dataclasses import dataclass
import math


class SteeringControlError(ValueError):
    """Raised when steering configuration or feedback is invalid."""


def _finite(value, name):
    result = float(value)
    if not math.isfinite(result):
        raise SteeringControlError("{} must be finite".format(name))
    return result


def _clamp(value, lower, upper):
    return min(max(value, lower), upper)


def normalize_degrees(angle_deg):
    """Wrap an angle to [-180, 180), including across encoder zero."""
    angle = _finite(angle_deg, "angle_deg")
    return (angle + 180.0) % 360.0 - 180.0


def articulation_angle_from_encoder(
    encoder_angle_deg,
    center_deg,
    sign,
    zero_deadband_deg=0.0,
):
    """Convert a 0..360 degree absolute encoder angle to articulation."""
    center = _finite(center_deg, "encoder center")
    direction = _finite(sign, "encoder sign")
    deadband = _finite(zero_deadband_deg, "encoder zero deadband")
    if direction not in (-1.0, 1.0):
        raise SteeringControlError("encoder sign must be +1 or -1")
    if not 0.0 <= deadband < 180.0:
        raise SteeringControlError("encoder zero deadband is invalid")
    articulation = direction * normalize_degrees(
        _finite(encoder_angle_deg, "encoder angle") - center
    )
    return 0.0 if abs(articulation) <= deadband else articulation


@dataclass(frozen=True)
class SteeringControllerConfig:
    kp_percent_per_deg: float
    stop_deadband_deg: float
    restart_error_deg: float
    minimum_effective_percent: float
    maximum_percent: float
    maximum_target_left_deg: float
    maximum_target_right_deg: float
    actual_limit_left_deg: float
    actual_limit_right_deg: float
    command_sign: float

    @classmethod
    def from_mapping(cls, values):
        config = cls(
            kp_percent_per_deg=_finite(
                values["kp_percent_per_deg"], "kp_percent_per_deg"
            ),
            stop_deadband_deg=_finite(
                values["stop_deadband_deg"], "stop_deadband_deg"
            ),
            restart_error_deg=_finite(
                values["restart_error_deg"], "restart_error_deg"
            ),
            minimum_effective_percent=_finite(
                values["minimum_effective_percent"],
                "minimum_effective_percent",
            ),
            maximum_percent=_finite(
                values["maximum_percent"], "maximum_percent"
            ),
            maximum_target_left_deg=_finite(
                values["maximum_target_left_deg"],
                "maximum_target_left_deg",
            ),
            maximum_target_right_deg=_finite(
                values["maximum_target_right_deg"],
                "maximum_target_right_deg",
            ),
            actual_limit_left_deg=_finite(
                values["actual_limit_left_deg"], "actual_limit_left_deg"
            ),
            actual_limit_right_deg=_finite(
                values["actual_limit_right_deg"], "actual_limit_right_deg"
            ),
            command_sign=_finite(values.get("command_sign", 1.0), "command_sign"),
        )
        config.validate()
        return config

    def validate(self):
        if self.kp_percent_per_deg < 0.0:
            raise SteeringControlError("steering Kp must be non-negative")
        if not 0.0 <= self.stop_deadband_deg < self.restart_error_deg:
            raise SteeringControlError(
                "steering restart error must exceed the stop deadband"
            )
        if not (
            0.0
            < self.minimum_effective_percent
            <= self.maximum_percent
            <= 100.0
        ):
            raise SteeringControlError("steering percent limits are invalid")
        if not 0.0 < self.maximum_target_left_deg < self.actual_limit_left_deg:
            raise SteeringControlError("left steering target/actual limits are invalid")
        if not (
            self.actual_limit_right_deg
            < self.maximum_target_right_deg
            < 0.0
        ):
            raise SteeringControlError("right steering target/actual limits are invalid")
        if self.command_sign not in (-1.0, 1.0):
            raise SteeringControlError("steering command sign must be +1 or -1")


@dataclass(frozen=True)
class SteeringControllerOutput:
    requested_target_deg: float
    limited_target_deg: float
    actual_deg: float
    error_deg: float
    steering_percent: float
    active: bool
    mode: str


class ArticulationPositionController:
    """Position outer-loop for a signed hydraulic steering-rate command."""

    def __init__(self, config):
        config.validate()
        self.config = config
        self.reset()

    def reset(self):
        self._active = False

    def step(self, target_deg, actual_deg, enabled=True):
        requested = _finite(target_deg, "target articulation angle")
        actual = _finite(actual_deg, "actual articulation angle")
        limited = _clamp(
            requested,
            self.config.maximum_target_right_deg,
            self.config.maximum_target_left_deg,
        )
        error = limited - actual
        if not enabled:
            self.reset()
            return SteeringControllerOutput(
                requested, limited, actual, error, 0.0, False, "DISABLED"
            )

        if actual >= self.config.actual_limit_left_deg and error > 0.0:
            self.reset()
            return SteeringControllerOutput(
                requested, limited, actual, error, 0.0, False, "LEFT_LIMIT"
            )
        if actual <= self.config.actual_limit_right_deg and error < 0.0:
            self.reset()
            return SteeringControllerOutput(
                requested, limited, actual, error, 0.0, False, "RIGHT_LIMIT"
            )

        magnitude_error = abs(error)
        if self._active and magnitude_error <= self.config.stop_deadband_deg:
            self._active = False
        elif (
            not self._active
            and magnitude_error >= self.config.restart_error_deg
        ):
            self._active = True

        if not self._active:
            return SteeringControllerOutput(
                requested, limited, actual, error, 0.0, False, "HOLD"
            )

        magnitude = self.config.minimum_effective_percent + (
            self.config.kp_percent_per_deg
            * max(0.0, magnitude_error - self.config.restart_error_deg)
        )
        magnitude = _clamp(
            magnitude,
            self.config.minimum_effective_percent,
            self.config.maximum_percent,
        )
        direction = 1.0 if error > 0.0 else -1.0
        command = self.config.command_sign * direction * magnitude
        mode = "LEFT" if error > 0.0 else "RIGHT"
        return SteeringControllerOutput(
            requested, limited, actual, error, command, True, mode
        )
