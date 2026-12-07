"""Pure-Python virtual articulated vehicle and CAN generator for dry tests."""

import math
from dataclasses import dataclass
from typing import Dict

from vehicle_can.drive_protocol import (
    DriveCommandValues,
    DriveProtocol,
    GEAR_FORWARD,
    GEAR_NEUTRAL,
    GEAR_REVERSE,
)
from vehicle_can.motion import PlanarIntegrator


@dataclass(frozen=True)
class VirtualCanFrame:
    channel: str
    arbitration_id: int
    is_extended: bool
    data: bytes


@dataclass(frozen=True)
class VirtualVehicleState:
    speed_kph: float
    direction_code: int
    manual_remote_mode_code: int
    key_position_code: int
    current_gear_code: int
    brake_active: bool
    parking_brake_valve_active: bool
    brake_pressure_bar: float
    steering_pump_pressure_bar: float
    vehicle_tilt_x_deg: float
    vehicle_tilt_y_deg: float
    steering_encoder_angle_deg: float
    motor_speed_rpm: float
    motor_torque_nm: float
    signed_speed_mps: float
    articulation_angle_deg: float
    articulation_rate_deg_per_sec: float
    x: float
    y: float
    yaw: float
    yaw_rate_rad_per_sec: float


def _clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def _set_bits(payload: int, value: int, start_bit: int, length: int) -> int:
    maximum = (1 << length) - 1
    integer = int(value)
    if integer < 0 or integer > maximum:
        raise ValueError("value {} does not fit {} bits".format(integer, length))
    mask = maximum << start_bit
    return (payload & ~mask) | (integer << start_bit)


def _ones_complement_angle_raw(angle_deg: float) -> int:
    magnitude = int(round(abs(float(angle_deg)) / 0.01))
    if magnitude > 0x7FFF:
        raise ValueError("virtual tilt angle is outside one-complement range")
    return 0xFFFF - magnitude if angle_deg < 0.0 else magnitude


class VirtualVehicleModel:
    """Small deterministic model used only by the virtual full-chain launch."""

    def __init__(
        self,
        protocol: DriveProtocol,
        max_speed_kph=12.0,
        acceleration_kph_per_sec=4.0,
        coast_deceleration_kph_per_sec=1.5,
        brake_deceleration_kph_per_sec=16.0,
        maximum_brake_pressure_bar=200.0,
        base_steering_pressure_bar=80.0,
        steering_pressure_span_bar=80.0,
        motor_rpm_per_kph=300.0,
        maximum_motor_torque_nm=800.0,
        front_length_m=1.8,
        rear_length_m=1.8,
        maximum_articulation_angle_deg=38.0,
        maximum_articulation_rate_deg_per_sec=18.0,
        steering_encoder_center_deg=0.0,
        steering_encoder_sign=-1.0,
    ):
        self.protocol = protocol
        self.max_speed_kph = float(max_speed_kph)
        self.acceleration_kph_per_sec = float(acceleration_kph_per_sec)
        self.coast_deceleration_kph_per_sec = float(
            coast_deceleration_kph_per_sec
        )
        self.brake_deceleration_kph_per_sec = float(
            brake_deceleration_kph_per_sec
        )
        self.maximum_brake_pressure_bar = float(maximum_brake_pressure_bar)
        self.base_steering_pressure_bar = float(base_steering_pressure_bar)
        self.steering_pressure_span_bar = float(steering_pressure_span_bar)
        self.motor_rpm_per_kph = float(motor_rpm_per_kph)
        self.maximum_motor_torque_nm = float(maximum_motor_torque_nm)
        self.front_length_m = float(front_length_m)
        self.rear_length_m = float(rear_length_m)
        self.maximum_articulation_angle_deg = float(
            maximum_articulation_angle_deg
        )
        self.maximum_articulation_rate_deg_per_sec = float(
            maximum_articulation_rate_deg_per_sec
        )
        self.steering_encoder_center_deg = float(steering_encoder_center_deg)
        self.steering_encoder_sign = float(steering_encoder_sign)
        numeric = (
            self.front_length_m,
            self.rear_length_m,
            self.maximum_articulation_angle_deg,
            self.maximum_articulation_rate_deg_per_sec,
            self.steering_encoder_center_deg,
            self.steering_encoder_sign,
        )
        if not all(math.isfinite(value) for value in numeric):
            raise ValueError("virtual articulated-vehicle parameters must be finite")
        if self.front_length_m <= 0.0 or self.rear_length_m <= 0.0:
            raise ValueError("virtual front/rear body lengths must be positive")
        if not 0.0 < self.maximum_articulation_angle_deg < 89.0:
            raise ValueError("virtual maximum articulation angle is invalid")
        if self.maximum_articulation_rate_deg_per_sec <= 0.0:
            raise ValueError("virtual articulation rate must be positive")
        if self.steering_encoder_sign not in (-1.0, 1.0):
            raise ValueError("virtual steering encoder sign must be +1 or -1")
        self.speed_kph = 0.0
        self.articulation_angle_deg = 0.0
        self._motion_direction_sign = 1.0
        self._integrator = PlanarIntegrator()

    def step(self, command: DriveCommandValues, dt: float) -> VirtualVehicleState:
        self.protocol.validate_command(command)
        dt = _clamp(float(dt), 0.0, 0.2)
        enabled = bool(command.enable)
        gear = int(command.gear) if enabled else GEAR_NEUTRAL
        throttle = float(command.throttle_percent) if enabled else 0.0
        brake = float(command.brake_percent) if enabled else 0.0
        steering = float(command.steering_percent) if enabled else 0.0

        if brake > 0.0:
            target_speed = 0.0
        elif gear in (GEAR_FORWARD, GEAR_REVERSE):
            target_speed = self.max_speed_kph * throttle / 100.0
        else:
            target_speed = 0.0

        if self.speed_kph < target_speed:
            self.speed_kph = min(
                target_speed,
                self.speed_kph + self.acceleration_kph_per_sec * dt,
            )
        else:
            deceleration = self.coast_deceleration_kph_per_sec
            if brake > 0.0:
                deceleration += (
                    self.brake_deceleration_kph_per_sec * brake / 100.0
                )
            self.speed_kph = max(
                target_speed, self.speed_kph - deceleration * dt
            )

        direction_code = {
            GEAR_NEUTRAL: 0,
            GEAR_FORWARD: 1,
            GEAR_REVERSE: 2,
        }[gear]
        if gear == GEAR_FORWARD:
            self._motion_direction_sign = 1.0
        elif gear == GEAR_REVERSE:
            self._motion_direction_sign = -1.0

        articulation_rate = (
            self.maximum_articulation_rate_deg_per_sec * steering / 100.0
        )
        previous_articulation = self.articulation_angle_deg
        self.articulation_angle_deg = _clamp(
            previous_articulation + articulation_rate * dt,
            -self.maximum_articulation_angle_deg,
            self.maximum_articulation_angle_deg,
        )
        middle_articulation = math.radians(
            0.5 * (previous_articulation + self.articulation_angle_deg)
        )
        signed_speed_mps = self._motion_direction_sign * self.speed_kph / 3.6
        denominator = self.front_length_m + self.rear_length_m * math.cos(
            middle_articulation
        )
        yaw_rate = (
            signed_speed_mps * math.sin(middle_articulation) / denominator
        )
        pose = self._integrator.step(signed_speed_mps, yaw_rate, dt)

        current_gear_code = 0 if gear == GEAR_NEUTRAL else 1
        direction_sign = -1.0 if gear == GEAR_REVERSE else 1.0
        motor_speed = direction_sign * self.speed_kph * self.motor_rpm_per_kph
        motor_torque = (
            direction_sign * self.maximum_motor_torque_nm * throttle / 100.0
            if gear != GEAR_NEUTRAL and brake <= 0.0
            else 0.0
        )
        return VirtualVehicleState(
            speed_kph=self.speed_kph,
            direction_code=direction_code,
            manual_remote_mode_code=2,
            key_position_code=2,
            current_gear_code=current_gear_code,
            brake_active=brake > 0.0,
            parking_brake_valve_active=(
                gear == GEAR_NEUTRAL and self.speed_kph <= 0.01
            ),
            brake_pressure_bar=(
                self.maximum_brake_pressure_bar * brake / 100.0
            ),
            steering_pump_pressure_bar=(
                self.base_steering_pressure_bar
                + self.steering_pressure_span_bar * abs(steering) / 100.0
            ),
            vehicle_tilt_x_deg=1.25,
            vehicle_tilt_y_deg=-0.75,
            steering_encoder_angle_deg=(
                self.steering_encoder_center_deg
                + self.steering_encoder_sign * self.articulation_angle_deg
            )
            % 360.0,
            motor_speed_rpm=motor_speed,
            motor_torque_nm=motor_torque,
            signed_speed_mps=signed_speed_mps,
            articulation_angle_deg=self.articulation_angle_deg,
            articulation_rate_deg_per_sec=articulation_rate,
            x=pose.x,
            y=pose.y,
            yaw=pose.yaw,
            yaw_rate_rad_per_sec=yaw_rate,
        )

    def frames(
        self,
        command: DriveCommandValues,
        state: VirtualVehicleState,
    ) -> Dict[str, VirtualCanFrame]:
        self.protocol.validate_command(command)
        effective = command if command.enable else DriveCommandValues(
            enable=True, gear=GEAR_NEUTRAL
        )

        state_1 = 0
        state_1 = _set_bits(
            state_1, int(state.parking_brake_valve_active), 0, 1
        )
        state_1 = _set_bits(state_1, state.direction_code, 16, 2)
        state_1 = _set_bits(state_1, state.key_position_code, 18, 2)
        state_1 = _set_bits(state_1, state.manual_remote_mode_code, 20, 2)
        state_1 = _set_bits(state_1, int(state.brake_active), 27, 1)
        state_1 = _set_bits(state_1, state.current_gear_code, 40, 3)

        pressure = 0
        brake_pressure_raw = int(round(state.brake_pressure_bar / 0.1))
        steering_pressure_raw = int(
            round(state.steering_pump_pressure_bar / 0.1)
        )
        pressure = _set_bits(pressure, _clamp(brake_pressure_raw, 0, 65535), 0, 16)
        pressure = _set_bits(
            pressure, _clamp(steering_pressure_raw, 0, 65535), 16, 16
        )

        speed = 0
        speed = _set_bits(speed, int(round(_clamp(state.speed_kph, 0, 255))), 40, 8)

        inclinometer = 0
        inclinometer = _set_bits(
            inclinometer,
            _ones_complement_angle_raw(state.vehicle_tilt_x_deg),
            0,
            16,
        )
        inclinometer = _set_bits(
            inclinometer,
            _ones_complement_angle_raw(state.vehicle_tilt_y_deg),
            16,
            16,
        )

        encoder_raw = int(
            round(state.steering_encoder_angle_deg / 360.0 * 4096.0)
        ) & 0x0FFF
        steering_encoder = _set_bits(0, encoder_raw, 0, 12)

        motor = 0
        motor_speed_raw = int(round(state.motor_speed_rpm + 6000.0))
        motor_torque_raw = int(round(state.motor_torque_nm + 3200.0))
        motor = _set_bits(motor, _clamp(motor_speed_raw, 0, 65535), 0, 16)
        motor = _set_bits(motor, _clamp(motor_torque_raw, 0, 65535), 16, 16)

        switches = 0
        switches = _set_bits(
            switches, int(effective.engine_start_switch), 0, 1
        )
        switches = _set_bits(
            switches, int(effective.engine_stop_switch), 1, 1
        )
        switches = _set_bits(
            switches, int(effective.gear == GEAR_NEUTRAL), 3, 1
        )
        switches = _set_bits(
            switches, int(effective.manual_auto_switch), 4, 1
        )
        switches = _set_bits(
            switches, int(effective.front_light_switch), 8, 1
        )
        switches = _set_bits(
            switches, int(effective.rear_light_switch), 9, 1
        )
        switches = _set_bits(
            switches, int(effective.high_low_beam_switch), 10, 1
        )
        switches = _set_bits(
            switches, int(effective.power_on_f3_switch), 16, 1
        )
        switches = _set_bits(switches, int(effective.emergency_stop), 17, 1)
        switches = _set_bits(
            switches, int(effective.parking_brake_request), 18, 1
        )
        switches = _set_bits(
            switches, int(effective.gear_up_request), 19, 1
        )
        switches = _set_bits(
            switches, int(effective.gear_down_request), 20, 1
        )
        switches = _set_bits(
            switches, int(effective.left_turn_light_request), 21, 1
        )
        switches = _set_bits(
            switches, int(effective.right_turn_light_request), 22, 1
        )
        switches = _set_bits(
            switches, int(effective.reverse_light_request), 23, 1
        )
        switches = _set_bits(switches, int(effective.horn_request), 24, 1)
        switches = _set_bits(
            switches, int(effective.gear == GEAR_FORWARD), 25, 1
        )
        switches = _set_bits(
            switches, int(effective.gear == GEAR_REVERSE), 26, 1
        )

        joystick = 0
        joystick = _set_bits(
            joystick, self.protocol.steering_to_raw(effective.steering_percent), 0, 16
        )
        joystick = _set_bits(
            joystick,
            int(self.protocol.working_device["boom_neutral_raw"]),
            16,
            16,
        )
        joystick = _set_bits(
            joystick,
            int(self.protocol.working_device["bucket_neutral_raw"]),
            32,
            16,
        )

        pedal = 0
        throttle_percent = (
            0.0 if effective.brake_percent > 0.0 else effective.throttle_percent
        )
        throttle_raw = int(round(10.0 * throttle_percent))
        brake_raw = int(round(10.0 * effective.brake_percent))
        pedal = _set_bits(pedal, throttle_raw, 0, 16)
        pedal = _set_bits(pedal, brake_raw, 16, 16)

        return {
            "vcu_state_1": VirtualCanFrame(
                "can3", 0x180180D2, True, state_1.to_bytes(8, "little")
            ),
            "vcu_state_4": VirtualCanFrame(
                "can3", 0x180480D2, True, pressure.to_bytes(8, "little")
            ),
            "vcu_state_14": VirtualCanFrame(
                "can3", 0x180E80D2, True, speed.to_bytes(8, "little")
            ),
            "vehicle_inclinometer": VirtualCanFrame(
                "can4", 0x111, False, inclinometer.to_bytes(8, "little")
            ),
            "steering_encoder": VirtualCanFrame(
                "can4", 0x18163011, True, steering_encoder.to_bytes(8, "little")
            ),
            "mcu_state_1": VirtualCanFrame(
                "can4", 0x18FF41F0, True, motor.to_bytes(8, "little")
            ),
            "drive_switch_feedback": VirtualCanFrame(
                "can4", 0x18148011, True, switches.to_bytes(8, "little")
            ),
            "drive_joystick_feedback": VirtualCanFrame(
                "can4", 0x18158011, True, joystick.to_bytes(8, "little")
            ),
            "drive_pedal_feedback": VirtualCanFrame(
                "can4", 0x18168011, True, pedal.to_bytes(8, "little")
            ),
        }
