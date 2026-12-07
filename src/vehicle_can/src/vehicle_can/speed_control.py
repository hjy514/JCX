"""Pure longitudinal speed-control logic shared by the ROS node and tests."""

from dataclasses import dataclass
import math


class SpeedControlError(ValueError):
    """Raised when speed-control configuration or input is invalid."""


def _finite(value, name):
    result = float(value)
    if not math.isfinite(result):
        raise SpeedControlError("{} must be finite".format(name))
    return result


def _positive(value, name, allow_zero=False):
    result = _finite(value, name)
    if result < 0.0 or (not allow_zero and result == 0.0):
        operator = "non-negative" if allow_zero else "positive"
        raise SpeedControlError("{} must be {}".format(name, operator))
    return result


def _clamp(value, lower, upper):
    return min(max(value, lower), upper)


def _move_towards(current, target, maximum_delta):
    if target > current:
        return min(target, current + maximum_delta)
    return max(target, current - maximum_delta)


@dataclass(frozen=True)
class SpeedControllerConfig:
    acceleration_limit_kph_s: float
    deceleration_limit_kph_s: float
    deadband_kph: float
    throttle_kp: float
    throttle_ki: float
    throttle_integral_limit: float
    maximum_throttle_percent: float
    brake_kp: float
    brake_ki: float
    brake_integral_limit: float
    maximum_brake_percent: float

    @classmethod
    def from_mapping(cls, values):
        config = cls(
            acceleration_limit_kph_s=_positive(
                values["target_acceleration_limit_kph_s"],
                "target_acceleration_limit_kph_s",
            ),
            deceleration_limit_kph_s=_positive(
                values["target_deceleration_limit_kph_s"],
                "target_deceleration_limit_kph_s",
            ),
            deadband_kph=_positive(
                values["speed_deadband_kph"], "speed_deadband_kph", True
            ),
            throttle_kp=_positive(values["throttle_kp"], "throttle_kp", True),
            throttle_ki=_positive(values["throttle_ki"], "throttle_ki", True),
            throttle_integral_limit=_positive(
                values["throttle_integral_limit"],
                "throttle_integral_limit",
                True,
            ),
            maximum_throttle_percent=_positive(
                values["maximum_throttle_percent"],
                "maximum_throttle_percent",
                True,
            ),
            brake_kp=_positive(values["brake_kp"], "brake_kp", True),
            brake_ki=_positive(values["brake_ki"], "brake_ki", True),
            brake_integral_limit=_positive(
                values["brake_integral_limit"], "brake_integral_limit", True
            ),
            maximum_brake_percent=_positive(
                values["maximum_brake_percent"],
                "maximum_brake_percent",
                True,
            ),
        )
        if config.maximum_throttle_percent > 100.0:
            raise SpeedControlError("maximum_throttle_percent must be <= 100")
        if config.maximum_brake_percent > 100.0:
            raise SpeedControlError("maximum_brake_percent must be <= 100")
        return config


@dataclass(frozen=True)
class SpeedControllerOutput:
    limited_target_speed_kph: float
    error_kph: float
    throttle_percent: float
    brake_percent: float
    mode: str


class SpeedPIController:
    """Rate-limited, mutually exclusive throttle/brake PI controller."""

    def __init__(self, config):
        self.config = config
        self.reset()

    def reset(self, limited_target_speed_kph=0.0):
        self._limited_target = max(
            0.0, _finite(limited_target_speed_kph, "limited_target_speed_kph")
        )
        self._throttle_integral = 0.0
        self._brake_integral = 0.0

    @property
    def limited_target_speed_kph(self):
        return self._limited_target

    def step(self, target_speed_kph, actual_speed_kph, dt):
        target = _positive(target_speed_kph, "target_speed_kph", True)
        actual = _positive(actual_speed_kph, "actual_speed_kph", True)
        dt = _positive(dt, "dt")

        rate = (
            self.config.acceleration_limit_kph_s
            if target > self._limited_target
            else self.config.deceleration_limit_kph_s
        )
        self._limited_target = _move_towards(
            self._limited_target, target, rate * dt
        )
        error = self._limited_target - actual

        if error > self.config.deadband_kph:
            self._brake_integral = 0.0
            candidate_integral = _clamp(
                self._throttle_integral + error * dt,
                0.0,
                self.config.throttle_integral_limit,
            )
            candidate = (
                self.config.throttle_kp * error
                + self.config.throttle_ki * candidate_integral
            )
            throttle = _clamp(
                candidate, 0.0, self.config.maximum_throttle_percent
            )
            if candidate <= self.config.maximum_throttle_percent:
                self._throttle_integral = candidate_integral
            return SpeedControllerOutput(
                self._limited_target, error, throttle, 0.0, "THROTTLE"
            )

        if error < -self.config.deadband_kph:
            self._throttle_integral = 0.0
            brake_error = -error
            candidate_integral = _clamp(
                self._brake_integral + brake_error * dt,
                0.0,
                self.config.brake_integral_limit,
            )
            candidate = (
                self.config.brake_kp * brake_error
                + self.config.brake_ki * candidate_integral
            )
            brake = _clamp(candidate, 0.0, self.config.maximum_brake_percent)
            if candidate <= self.config.maximum_brake_percent:
                self._brake_integral = candidate_integral
            return SpeedControllerOutput(
                self._limited_target, error, 0.0, brake, "BRAKE"
            )

        # The VCU speed currently changes in 1 km/h steps. Do not let stored
        # integral keep driving while the quantized value is inside deadband.
        self._throttle_integral *= 0.9
        self._brake_integral *= 0.9
        return SpeedControllerOutput(
            self._limited_target, error, 0.0, 0.0, "DEADBAND"
        )
