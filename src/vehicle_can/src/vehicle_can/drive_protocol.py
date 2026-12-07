"""Encoding and calibration for the autonomous-drive CAN command frames.

This module intentionally has no ROS or SocketCAN dependency.  Keeping the
bit packing here makes it possible to verify every transmitted byte in unit
tests before a real CAN interface is opened.
"""

import math
from dataclasses import dataclass, replace
from typing import Any, Dict, Mapping, Tuple

import yaml


GEAR_NEUTRAL = 0
GEAR_FORWARD = 1
GEAR_REVERSE = 2
VALID_GEARS = (GEAR_NEUTRAL, GEAR_FORWARD, GEAR_REVERSE)


class DriveProtocolError(ValueError):
    """Raised when a command or the transmit protocol is unsafe/invalid."""


def _as_int(value: Any) -> int:
    if isinstance(value, str):
        return int(value, 0)
    return int(value)


def _mapping(parent: Mapping[str, Any], key: str) -> Mapping[str, Any]:
    value = parent.get(key)
    if not isinstance(value, Mapping):
        raise DriveProtocolError("{!r} must be a mapping".format(key))
    return value


def _finite_float(value: Any, name: str) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise DriveProtocolError("{} must be finite".format(name))
    return result


@dataclass(frozen=True)
class DriveCommandValues:
    enable: bool = False
    gear: int = GEAR_NEUTRAL
    steering_percent: float = 0.0
    throttle_percent: float = 0.0
    brake_percent: float = 0.0
    engine_start_switch: bool = False
    engine_stop_switch: bool = False
    manual_auto_switch: bool = False
    power_on_f3_switch: bool = False
    parking_brake_request: bool = False
    emergency_stop: bool = False
    gear_up_request: bool = False
    gear_down_request: bool = False
    front_light_switch: bool = False
    rear_light_switch: bool = False
    high_low_beam_switch: bool = False
    left_turn_light_request: bool = False
    right_turn_light_request: bool = False
    reverse_light_request: bool = False
    horn_request: bool = False


@dataclass(frozen=True)
class EncodedCanFrame:
    name: str
    arbitration_id: int
    is_extended: bool
    data: bytes


class DriveProtocol:
    """Validated encoder loaded from ``config/drive_control.yaml``."""

    REQUIRED_FRAMES = (
        "switch_command",
        "joystick_command",
        "pedal_command",
    )

    def __init__(self, document: Mapping[str, Any]):
        interface = _mapping(document, "interface")
        runtime = _mapping(document, "runtime")
        topics = _mapping(document, "topics")
        control = _mapping(document, "control")
        arming = _mapping(document, "arming")
        failsafe = _mapping(document, "failsafe")

        self.channel = str(interface.get("channel", "")).strip()
        self.logical_channel = str(
            interface.get("logical_channel", "can4")
        ).strip()
        self.bitrate = _as_int(interface.get("bitrate", 250000))
        if not self.channel or not self.logical_channel or self.bitrate <= 0:
            raise DriveProtocolError("invalid CAN interface configuration")

        self.send_period_sec = (
            _finite_float(runtime.get("send_period_ms"), "send_period_ms")
            / 1000.0
        )
        self.command_timeout_sec = (
            _finite_float(
                runtime.get("command_timeout_ms"), "command_timeout_ms"
            )
            / 1000.0
        )
        self.send_timeout_sec = _finite_float(
            runtime.get("send_timeout_sec", 0.01), "send_timeout_sec"
        )
        self.shutdown_frame_repetitions = _as_int(
            runtime.get("shutdown_frame_repetitions", 3)
        )
        self.require_feedback_before_arm = bool(
            runtime.get("require_feedback_before_arm", False)
        )
        self.feedback_timeout_sec = (
            _finite_float(
                runtime.get("feedback_timeout_ms", 350),
                "feedback_timeout_ms",
            )
            / 1000.0
        )
        if (
            self.send_period_sec <= 0.0
            or self.command_timeout_sec <= self.send_period_sec
            or self.send_timeout_sec < 0.0
            or self.shutdown_frame_repetitions < 0
            or self.feedback_timeout_sec <= 0.0
        ):
            raise DriveProtocolError("invalid runtime timing configuration")

        self.command_topic = str(topics.get("command", "")).strip()
        self.feedback_topic = str(topics.get("feedback", "")).strip()
        self.status_topic = str(topics.get("status", "")).strip()
        self.arm_service = str(topics.get("arm_service", "")).strip()
        if not all(
            (
                self.command_topic,
                self.feedback_topic,
                self.status_topic,
                self.arm_service,
            )
        ):
            raise DriveProtocolError("all ROS topic/service names are required")

        self.steering = dict(_mapping(control, "steering"))
        self.working_device = dict(_mapping(control, "working_device"))
        self.throttle = dict(_mapping(control, "throttle"))
        self.brake = dict(_mapping(control, "brake"))
        self.heartbeat = dict(_mapping(control, "heartbeat"))
        self.arming = dict(arming)

        self._validate_calibration()
        self.failsafe = DriveCommandValues(
            enable=True,
            gear=self._parse_gear(failsafe.get("gear", "neutral")),
            steering_percent=_finite_float(
                failsafe.get("steering_percent", 0.0),
                "failsafe.steering_percent",
            ),
            throttle_percent=_finite_float(
                failsafe.get("throttle_percent", 0.0),
                "failsafe.throttle_percent",
            ),
            brake_percent=_finite_float(
                failsafe.get("brake_percent", 100.0),
                "failsafe.brake_percent",
            ),
            engine_start_switch=bool(
                failsafe.get("engine_start_switch", False)
            ),
            engine_stop_switch=bool(
                failsafe.get("engine_stop_switch", False)
            ),
            manual_auto_switch=bool(
                failsafe.get("manual_auto_switch", False)
            ),
            power_on_f3_switch=bool(
                failsafe.get("power_on_f3_switch", False)
            ),
            parking_brake_request=bool(
                failsafe.get("parking_brake_request", False)
            ),
            emergency_stop=bool(failsafe.get("emergency_stop", False)),
            gear_up_request=bool(
                failsafe.get("gear_up_request", False)
            ),
            gear_down_request=bool(
                failsafe.get("gear_down_request", False)
            ),
            front_light_switch=bool(
                failsafe.get("front_light_switch", False)
            ),
            rear_light_switch=bool(
                failsafe.get("rear_light_switch", False)
            ),
            high_low_beam_switch=bool(
                failsafe.get("high_low_beam_switch", False)
            ),
            left_turn_light_request=bool(
                failsafe.get("left_turn_light_request", False)
            ),
            right_turn_light_request=bool(
                failsafe.get("right_turn_light_request", False)
            ),
            reverse_light_request=bool(
                failsafe.get("reverse_light_request", False)
            ),
            horn_request=bool(failsafe.get("horn_request", False)),
        )
        self.validate_command(self.failsafe)

        frames = _mapping(document, "tx_frames")
        self.frames: Dict[str, Dict[str, Any]] = {}
        for name in self.REQUIRED_FRAMES:
            frame = frames.get(name)
            if not isinstance(frame, Mapping):
                raise DriveProtocolError(
                    "tx frame {!r} is required".format(name)
                )
            self.frames[name] = self._validate_frame(name, frame)

    @classmethod
    def from_file(cls, path: str) -> "DriveProtocol":
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        if not isinstance(document, Mapping):
            raise DriveProtocolError("protocol root must be a mapping")
        return cls(document)

    @staticmethod
    def _parse_gear(value: Any) -> int:
        names = {
            "neutral": GEAR_NEUTRAL,
            "forward": GEAR_FORWARD,
            "reverse": GEAR_REVERSE,
        }
        if isinstance(value, str) and value.lower() in names:
            return names[value.lower()]
        result = _as_int(value)
        if result not in VALID_GEARS:
            raise DriveProtocolError("invalid gear: {!r}".format(value))
        return result

    def _validate_calibration(self) -> None:
        input_min = _finite_float(
            self.steering["input_min_percent"],
            "steering.input_min_percent",
        )
        input_max = _finite_float(
            self.steering["input_max_percent"],
            "steering.input_max_percent",
        )
        raw_min = _as_int(self.steering["raw_min"])
        raw_center = _as_int(self.steering["raw_center"])
        raw_max = _as_int(self.steering["raw_max"])
        deadband = _as_int(self.steering.get("feedback_deadband_raw", 0))
        if not (
            input_min < 0.0 < input_max
            and raw_min < raw_center < raw_max
            and deadband >= 0
        ):
            raise DriveProtocolError("invalid steering calibration")

        for name, calibration in (
            ("throttle", self.throttle),
            ("brake", self.brake),
        ):
            minimum = _finite_float(
                calibration["min_percent"], name + ".min_percent"
            )
            maximum = _finite_float(
                calibration["max_percent"], name + ".max_percent"
            )
            raw_minimum = _as_int(calibration["raw_min"])
            raw_maximum = _as_int(calibration["raw_max"])
            if minimum >= maximum or raw_minimum >= raw_maximum:
                raise DriveProtocolError("invalid {} calibration".format(name))

        heartbeat_min = _as_int(self.heartbeat.get("initial_value", 0))
        heartbeat_max = _as_int(self.heartbeat["maximum_value"])
        heartbeat_increment = _as_int(self.heartbeat.get("increment", 1))
        if not (
            0 <= heartbeat_min <= heartbeat_max <= 255
            and heartbeat_increment > 0
        ):
            raise DriveProtocolError("invalid heartbeat configuration")

        for name in ("boom_neutral_raw", "bucket_neutral_raw", "reserved_raw"):
            value = _as_int(self.working_device[name])
            if not 0 <= value <= 0xFFFF:
                raise DriveProtocolError("{} is outside uint16".format(name))

    @staticmethod
    def _validate_frame(name: str, frame: Mapping[str, Any]) -> Dict[str, Any]:
        frame_id = _as_int(frame["id"])
        extended = bool(frame.get("extended", False))
        dlc = _as_int(frame.get("dlc", 8))
        if not 1 <= dlc <= 8:
            raise DriveProtocolError("{} has invalid DLC".format(name))
        maximum_id = 0x1FFFFFFF if extended else 0x7FF
        if not 0 <= frame_id <= maximum_id:
            raise DriveProtocolError("{} has invalid CAN id".format(name))

        signals = frame.get("signals")
        if not isinstance(signals, Mapping) or not signals:
            raise DriveProtocolError("{} has no signals".format(name))
        copied_signals: Dict[str, Dict[str, int]] = {}
        used_bits = 0
        for signal_name, signal in signals.items():
            if not isinstance(signal, Mapping):
                raise DriveProtocolError(
                    "{}.{} must be a mapping".format(name, signal_name)
                )
            start = _as_int(signal["start_bit"])
            length = _as_int(signal["length"])
            if start < 0 or length <= 0 or start + length > dlc * 8:
                raise DriveProtocolError(
                    "{}.{} exceeds payload".format(name, signal_name)
                )
            mask = ((1 << length) - 1) << start
            if used_bits & mask:
                raise DriveProtocolError("{} signals overlap".format(name))
            used_bits |= mask
            copied_signals[str(signal_name)] = {
                "start_bit": start,
                "length": length,
            }
        return {
            "id": frame_id,
            "extended": extended,
            "dlc": dlc,
            "period_ms": float(frame.get("period_ms", 0.0)),
            "signals": copied_signals,
        }

    def validate_command(self, command: DriveCommandValues) -> None:
        if int(command.gear) not in VALID_GEARS:
            raise DriveProtocolError("gear must be neutral, forward, or reverse")
        self._validate_percent(
            command.steering_percent,
            self.steering["input_min_percent"],
            self.steering["input_max_percent"],
            "steering_percent",
        )
        self._validate_percent(
            command.throttle_percent,
            self.throttle["min_percent"],
            self.throttle["max_percent"],
            "throttle_percent",
        )
        self._validate_percent(
            command.brake_percent,
            self.brake["min_percent"],
            self.brake["max_percent"],
            "brake_percent",
        )
        if command.engine_start_switch and command.engine_stop_switch:
            raise DriveProtocolError(
                "engine_start_switch and engine_stop_switch cannot both be true"
            )
        if command.gear_up_request and command.gear_down_request:
            raise DriveProtocolError(
                "gear_up_request and gear_down_request cannot both be true"
            )

    @staticmethod
    def _validate_percent(value: Any, minimum: Any, maximum: Any, name: str) -> None:
        number = _finite_float(value, name)
        if number < float(minimum) or number > float(maximum):
            raise DriveProtocolError(
                "{}={} is outside [{}, {}]".format(
                    name, number, minimum, maximum
                )
            )

    def steering_to_raw(self, percent: float) -> int:
        self._validate_percent(
            percent,
            self.steering["input_min_percent"],
            self.steering["input_max_percent"],
            "steering_percent",
        )
        value = float(percent)
        if bool(self.steering.get("inverted", False)):
            value = -value
        center = _as_int(self.steering["raw_center"])
        if value >= 0.0:
            span = _as_int(self.steering["raw_max"]) - center
            raw = center + span * value / float(
                self.steering["input_max_percent"]
            )
        else:
            span = center - _as_int(self.steering["raw_min"])
            raw = center + span * value / abs(
                float(self.steering["input_min_percent"])
            )
        return int(round(raw))

    def steering_from_raw(self, raw: int) -> float:
        raw = _as_int(raw)
        raw_min = _as_int(self.steering["raw_min"])
        center = _as_int(self.steering["raw_center"])
        raw_max = _as_int(self.steering["raw_max"])
        if not raw_min <= raw <= raw_max:
            raise DriveProtocolError("steering feedback is outside calibration")
        if abs(raw - center) <= _as_int(
            self.steering.get("feedback_deadband_raw", 0)
        ):
            return 0.0
        if raw >= center:
            percent = (raw - center) * float(
                self.steering["input_max_percent"]
            ) / (raw_max - center)
        else:
            percent = (raw - center) * abs(
                float(self.steering["input_min_percent"])
            ) / (center - raw_min)
        if bool(self.steering.get("inverted", False)):
            percent = -percent
        return percent

    @staticmethod
    def _linear_to_raw(percent: float, calibration: Mapping[str, Any]) -> int:
        minimum = float(calibration["min_percent"])
        maximum = float(calibration["max_percent"])
        raw_minimum = _as_int(calibration["raw_min"])
        raw_maximum = _as_int(calibration["raw_max"])
        ratio = (float(percent) - minimum) / (maximum - minimum)
        return int(round(raw_minimum + ratio * (raw_maximum - raw_minimum)))

    def pedal_raw_to_percent(
        self, raw: int, calibration: Mapping[str, Any]
    ) -> float:
        raw = _as_int(raw)
        raw_minimum = _as_int(calibration["raw_min"])
        raw_maximum = _as_int(calibration["raw_max"])
        if not raw_minimum <= raw <= raw_maximum:
            raise DriveProtocolError("pedal feedback is outside calibration")
        ratio = (raw - raw_minimum) / float(raw_maximum - raw_minimum)
        return float(calibration["min_percent"]) + ratio * (
            float(calibration["max_percent"])
            - float(calibration["min_percent"])
        )

    def _pack(self, frame_name: str, values: Mapping[str, int]) -> EncodedCanFrame:
        frame = self.frames[frame_name]
        raw_payload = 0
        for signal_name, value in values.items():
            signal = frame["signals"].get(signal_name)
            if signal is None:
                raise DriveProtocolError(
                    "{} has no signal {!r}".format(frame_name, signal_name)
                )
            integer = _as_int(value)
            if not 0 <= integer < (1 << signal["length"]):
                raise DriveProtocolError(
                    "{}.{} value {} does not fit".format(
                        frame_name, signal_name, integer
                    )
                )
            raw_payload |= integer << signal["start_bit"]
        return EncodedCanFrame(
            name=frame_name,
            arbitration_id=frame["id"],
            is_extended=frame["extended"],
            data=raw_payload.to_bytes(frame["dlc"], "little"),
        )

    def encode(
        self, command: DriveCommandValues, alive_counter: int
    ) -> Tuple[EncodedCanFrame, EncodedCanFrame, EncodedCanFrame]:
        self.validate_command(command)
        effective = command if command.enable else self.failsafe

        heartbeat_max = _as_int(self.heartbeat["maximum_value"])
        alive_counter = _as_int(alive_counter)
        if not 0 <= alive_counter <= heartbeat_max:
            raise DriveProtocolError("alive counter is outside configured range")

        # Service brake always has priority over propulsion.
        throttle_percent = (
            0.0 if effective.brake_percent > 0.0 else effective.throttle_percent
        )
        switch_frame = self._pack(
            "switch_command",
            {
                "engine_start_switch": int(effective.engine_start_switch),
                "engine_stop_switch": int(effective.engine_stop_switch),
                "neutral_request": int(effective.gear == GEAR_NEUTRAL),
                "manual_auto_switch": int(effective.manual_auto_switch),
                "forward_request": int(effective.gear == GEAR_FORWARD),
                "reverse_request": int(effective.gear == GEAR_REVERSE),
                "power_on_f3_switch": int(effective.power_on_f3_switch),
                "parking_brake_request": int(
                    effective.parking_brake_request
                ),
                "emergency_stop": int(effective.emergency_stop),
                "gear_up_request": int(effective.gear_up_request),
                "gear_down_request": int(effective.gear_down_request),
                "front_light_switch": int(effective.front_light_switch),
                "rear_light_switch": int(effective.rear_light_switch),
                "high_low_beam_switch": int(
                    effective.high_low_beam_switch
                ),
                "left_turn_light_request": int(
                    effective.left_turn_light_request
                ),
                "right_turn_light_request": int(
                    effective.right_turn_light_request
                ),
                "reverse_light_request": int(
                    effective.reverse_light_request
                ),
                "horn_request": int(effective.horn_request),
                "alive_counter": alive_counter,
            },
        )
        joystick_frame = self._pack(
            "joystick_command",
            {
                "steering_raw": self.steering_to_raw(
                    effective.steering_percent
                ),
                "boom_raw": _as_int(
                    self.working_device["boom_neutral_raw"]
                ),
                "bucket_raw": _as_int(
                    self.working_device["bucket_neutral_raw"]
                ),
                "reserved_raw": _as_int(
                    self.working_device["reserved_raw"]
                ),
            },
        )
        pedal_frame = self._pack(
            "pedal_command",
            {
                "throttle_raw": self._linear_to_raw(
                    throttle_percent, self.throttle
                ),
                "brake_raw": self._linear_to_raw(
                    effective.brake_percent, self.brake
                ),
                "reserved_1_raw": 0,
                "reserved_2_raw": 0,
            },
        )
        return switch_frame, joystick_frame, pedal_frame

    def next_alive_counter(self, value: int) -> int:
        maximum = _as_int(self.heartbeat["maximum_value"])
        increment = _as_int(self.heartbeat.get("increment", 1))
        initial = _as_int(self.heartbeat.get("initial_value", 0))
        span = maximum - initial + 1
        return initial + ((_as_int(value) - initial + increment) % span)

    def command_is_safe_to_arm(self, command: DriveCommandValues) -> bool:
        self.validate_command(command)
        if not command.enable:
            return False
        if bool(self.arming.get("require_neutral", True)) and (
            command.gear != GEAR_NEUTRAL
        ):
            return False
        if command.throttle_percent > float(
            self.arming.get("maximum_throttle_percent", 0.0)
        ):
            return False
        if command.brake_percent < float(
            self.arming.get("minimum_brake_percent", 0.0)
        ):
            return False
        return True

    def failsafe_with_enable(self) -> DriveCommandValues:
        """Return the configured fail-safe command as an enabled CAN payload."""
        return replace(self.failsafe, enable=True)
