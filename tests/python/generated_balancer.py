"""Auto-generated IPC bindings using C++26 static reflection."""

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Any

class MsgId(IntEnum):
    """Balancer UDP message identifiers."""
    PhysicsTick = 1
    MotorTargets = 3002
    SystemTelemetry = 3003
    SimStartRun = 3005
    SimStartAck = 3006
    SimStopRun = 3007
    SimRunDone = 3008
    ImuRawData = 3009
    SimulatorTelemetry = 3010
    ExternalJoystickCommand = 3011
    PidConfigOverride = 3012
    PidConfigStatus = 3013

BalancerMsgId = MsgId

@dataclass
class PhysicsTickPayload:
    WIRE_SIZE = 16
    dt_s: float
    timestamp_us: int

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dQ", self.dt_s, self.timestamp_us))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "PhysicsTickPayload":
        offset = 0
        dt_s, timestamp_us = struct.unpack_from("<dQ", data, offset)
        offset += struct.calcsize("<dQ")
        return cls(dt_s=dt_s, timestamp_us=timestamp_us)

    @classmethod
    def unpack(cls, data: bytes) -> "PhysicsTickPayload":
        return cls.unpack_wire(data)

@dataclass
class MotorTargetsPayload:
    WIRE_SIZE = 16
    left_sps: float
    right_sps: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dd", self.left_sps, self.right_sps))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "MotorTargetsPayload":
        offset = 0
        left_sps, right_sps = struct.unpack_from("<dd", data, offset)
        offset += struct.calcsize("<dd")
        return cls(left_sps=left_sps, right_sps=right_sps)

    @classmethod
    def unpack(cls, data: bytes) -> "MotorTargetsPayload":
        return cls.unpack_wire(data)

@dataclass
class ImuTelemetryPayload:
    WIRE_SIZE = 32
    raw_acc_pitch_deg: float
    fused_pitch_deg: float
    gyro_pitch_rate_dps: float
    filtered_pitch_rate_dps: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dddd", self.raw_acc_pitch_deg, self.fused_pitch_deg, self.gyro_pitch_rate_dps, self.filtered_pitch_rate_dps))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "ImuTelemetryPayload":
        offset = 0
        raw_acc_pitch_deg, fused_pitch_deg, gyro_pitch_rate_dps, filtered_pitch_rate_dps = struct.unpack_from("<dddd", data, offset)
        offset += struct.calcsize("<dddd")
        return cls(raw_acc_pitch_deg=raw_acc_pitch_deg, fused_pitch_deg=fused_pitch_deg, gyro_pitch_rate_dps=gyro_pitch_rate_dps, filtered_pitch_rate_dps=filtered_pitch_rate_dps)

    @classmethod
    def unpack(cls, data: bytes) -> "ImuTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class MotorTelemetryPayload:
    WIRE_SIZE = 72
    left_target_sps: float
    right_target_sps: float
    left_slewed_sps: float
    right_slewed_sps: float
    motor_update_dt_ms: float
    motor_feedback_age_ms: float
    left_actual_steps: int
    right_actual_steps: int
    actuator_saturation_flags: int

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddddddqqI4x", self.left_target_sps, self.right_target_sps, self.left_slewed_sps, self.right_slewed_sps, self.motor_update_dt_ms, self.motor_feedback_age_ms, self.left_actual_steps, self.right_actual_steps, self.actuator_saturation_flags))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "MotorTelemetryPayload":
        offset = 0
        left_target_sps, right_target_sps, left_slewed_sps, right_slewed_sps, motor_update_dt_ms, motor_feedback_age_ms, left_actual_steps, right_actual_steps, actuator_saturation_flags = struct.unpack_from("<ddddddqqI4x", data, offset)
        offset += struct.calcsize("<ddddddqqI4x")
        return cls(left_target_sps=left_target_sps, right_target_sps=right_target_sps, left_slewed_sps=left_slewed_sps, right_slewed_sps=right_slewed_sps, motor_update_dt_ms=motor_update_dt_ms, motor_feedback_age_ms=motor_feedback_age_ms, left_actual_steps=left_actual_steps, right_actual_steps=right_actual_steps, actuator_saturation_flags=actuator_saturation_flags)

    @classmethod
    def unpack(cls, data: bytes) -> "MotorTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class AttitudeTelemetryPayload:
    WIRE_SIZE = 56
    pitch_deg: float
    pitch_rate_dps: float
    drive_pitch_target_deg: float
    final_pitch_target_deg: float
    pitch_target_unclamped_deg: float
    pitch_error_deg: float
    pitch_target_limit_reason: int

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddddddB7x", self.pitch_deg, self.pitch_rate_dps, self.drive_pitch_target_deg, self.final_pitch_target_deg, self.pitch_target_unclamped_deg, self.pitch_error_deg, self.pitch_target_limit_reason))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "AttitudeTelemetryPayload":
        offset = 0
        pitch_deg, pitch_rate_dps, drive_pitch_target_deg, final_pitch_target_deg, pitch_target_unclamped_deg, pitch_error_deg, pitch_target_limit_reason = struct.unpack_from("<ddddddB7x", data, offset)
        offset += struct.calcsize("<ddddddB7x")
        return cls(pitch_deg=pitch_deg, pitch_rate_dps=pitch_rate_dps, drive_pitch_target_deg=drive_pitch_target_deg, final_pitch_target_deg=final_pitch_target_deg, pitch_target_unclamped_deg=pitch_target_unclamped_deg, pitch_error_deg=pitch_error_deg, pitch_target_limit_reason=pitch_target_limit_reason)

    @classmethod
    def unpack(cls, data: bytes) -> "AttitudeTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class ObserverTelemetryPayload:
    WIRE_SIZE = 32
    raw_completed_velocity_sps: float
    corrected_axle_velocity_sps: float
    velocity_control_sps: float
    completed_step_acceleration_sps2: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dddd", self.raw_completed_velocity_sps, self.corrected_axle_velocity_sps, self.velocity_control_sps, self.completed_step_acceleration_sps2))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "ObserverTelemetryPayload":
        offset = 0
        raw_completed_velocity_sps, corrected_axle_velocity_sps, velocity_control_sps, completed_step_acceleration_sps2 = struct.unpack_from("<dddd", data, offset)
        offset += struct.calcsize("<dddd")
        return cls(raw_completed_velocity_sps=raw_completed_velocity_sps, corrected_axle_velocity_sps=corrected_axle_velocity_sps, velocity_control_sps=velocity_control_sps, completed_step_acceleration_sps2=completed_step_acceleration_sps2)

    @classmethod
    def unpack(cls, data: bytes) -> "ObserverTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class BalanceTelemetryPayload:
    WIRE_SIZE = 32
    pitch_feedback_sps: float
    pitch_rate_feedback_sps: float
    pitch_accel_feedback_sps: float
    balance_unclamped_sps: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dddd", self.pitch_feedback_sps, self.pitch_rate_feedback_sps, self.pitch_accel_feedback_sps, self.balance_unclamped_sps))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "BalanceTelemetryPayload":
        offset = 0
        pitch_feedback_sps, pitch_rate_feedback_sps, pitch_accel_feedback_sps, balance_unclamped_sps = struct.unpack_from("<dddd", data, offset)
        offset += struct.calcsize("<dddd")
        return cls(pitch_feedback_sps=pitch_feedback_sps, pitch_rate_feedback_sps=pitch_rate_feedback_sps, pitch_accel_feedback_sps=pitch_accel_feedback_sps, balance_unclamped_sps=balance_unclamped_sps)

    @classmethod
    def unpack(cls, data: bytes) -> "BalanceTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class MotionTelemetryPayload:
    WIRE_SIZE = 104
    user_velocity_mps: float
    reference_velocity_mps: float
    reference_acceleration_mps2: float
    reference_jerk_mps3: float
    velocity_feedback_estimate_mps: float
    velocity_error_mps: float
    velocity_p_acceleration_mps2: float
    velocity_i_acceleration_mps2: float
    velocity_integral_state_mps_s: float
    velocity_feedback_acceleration_mps2: float
    acceleration_raw_mps2: float
    acceleration_cmd_mps2: float
    velocity_feedback_valid: bool
    planner_acceleration_limited: bool
    planner_jerk_limited: bool
    velocity_integral_limited: bool
    velocity_anti_windup_active: bool
    outer_acceleration_limited: bool
    outer_pitch_target_limited: bool

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dddddddddddd???????1x", self.user_velocity_mps, self.reference_velocity_mps, self.reference_acceleration_mps2, self.reference_jerk_mps3, self.velocity_feedback_estimate_mps, self.velocity_error_mps, self.velocity_p_acceleration_mps2, self.velocity_i_acceleration_mps2, self.velocity_integral_state_mps_s, self.velocity_feedback_acceleration_mps2, self.acceleration_raw_mps2, self.acceleration_cmd_mps2, self.velocity_feedback_valid, self.planner_acceleration_limited, self.planner_jerk_limited, self.velocity_integral_limited, self.velocity_anti_windup_active, self.outer_acceleration_limited, self.outer_pitch_target_limited))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "MotionTelemetryPayload":
        offset = 0
        user_velocity_mps, reference_velocity_mps, reference_acceleration_mps2, reference_jerk_mps3, velocity_feedback_estimate_mps, velocity_error_mps, velocity_p_acceleration_mps2, velocity_i_acceleration_mps2, velocity_integral_state_mps_s, velocity_feedback_acceleration_mps2, acceleration_raw_mps2, acceleration_cmd_mps2, velocity_feedback_valid, planner_acceleration_limited, planner_jerk_limited, velocity_integral_limited, velocity_anti_windup_active, outer_acceleration_limited, outer_pitch_target_limited = struct.unpack_from("<dddddddddddd???????1x", data, offset)
        offset += struct.calcsize("<dddddddddddd???????1x")
        return cls(user_velocity_mps=user_velocity_mps, reference_velocity_mps=reference_velocity_mps, reference_acceleration_mps2=reference_acceleration_mps2, reference_jerk_mps3=reference_jerk_mps3, velocity_feedback_estimate_mps=velocity_feedback_estimate_mps, velocity_error_mps=velocity_error_mps, velocity_p_acceleration_mps2=velocity_p_acceleration_mps2, velocity_i_acceleration_mps2=velocity_i_acceleration_mps2, velocity_integral_state_mps_s=velocity_integral_state_mps_s, velocity_feedback_acceleration_mps2=velocity_feedback_acceleration_mps2, acceleration_raw_mps2=acceleration_raw_mps2, acceleration_cmd_mps2=acceleration_cmd_mps2, velocity_feedback_valid=velocity_feedback_valid, planner_acceleration_limited=planner_acceleration_limited, planner_jerk_limited=planner_jerk_limited, velocity_integral_limited=velocity_integral_limited, velocity_anti_windup_active=velocity_anti_windup_active, outer_acceleration_limited=outer_acceleration_limited, outer_pitch_target_limited=outer_pitch_target_limited)

    @classmethod
    def unpack(cls, data: bytes) -> "MotionTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class ConfigPidValuesPayload:
    WIRE_SIZE = 152
    drive_max_velocity_mps: float
    velocity_gain_per_s: float
    velocity_feedback_cutoff_hz: float
    outer_pitch_limit_deg: float
    fixed_com_trim_deg: float
    adaptive_com_trim_enabled: float
    adaptive_com_trim_gain_deg_per_mps_s: float
    adaptive_com_trim_limit_deg: float
    turn_max_sps: float
    balance_max_sps: float
    pitch_gain: float
    pitch_rate_gain: float
    pitch_accel_gain: float
    planner_max_acceleration_mps2: float
    planner_max_deceleration_mps2: float
    planner_max_jerk_mps3: float
    velocity_i_gain_per_s2: float
    velocity_i_leak_time_s: float
    velocity_i_acceleration_limit_mps2: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddddddddddddddddddd", self.drive_max_velocity_mps, self.velocity_gain_per_s, self.velocity_feedback_cutoff_hz, self.outer_pitch_limit_deg, self.fixed_com_trim_deg, self.adaptive_com_trim_enabled, self.adaptive_com_trim_gain_deg_per_mps_s, self.adaptive_com_trim_limit_deg, self.turn_max_sps, self.balance_max_sps, self.pitch_gain, self.pitch_rate_gain, self.pitch_accel_gain, self.planner_max_acceleration_mps2, self.planner_max_deceleration_mps2, self.planner_max_jerk_mps3, self.velocity_i_gain_per_s2, self.velocity_i_leak_time_s, self.velocity_i_acceleration_limit_mps2))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "ConfigPidValuesPayload":
        offset = 0
        drive_max_velocity_mps, velocity_gain_per_s, velocity_feedback_cutoff_hz, outer_pitch_limit_deg, fixed_com_trim_deg, adaptive_com_trim_enabled, adaptive_com_trim_gain_deg_per_mps_s, adaptive_com_trim_limit_deg, turn_max_sps, balance_max_sps, pitch_gain, pitch_rate_gain, pitch_accel_gain, planner_max_acceleration_mps2, planner_max_deceleration_mps2, planner_max_jerk_mps3, velocity_i_gain_per_s2, velocity_i_leak_time_s, velocity_i_acceleration_limit_mps2 = struct.unpack_from("<ddddddddddddddddddd", data, offset)
        offset += struct.calcsize("<ddddddddddddddddddd")
        return cls(drive_max_velocity_mps=drive_max_velocity_mps, velocity_gain_per_s=velocity_gain_per_s, velocity_feedback_cutoff_hz=velocity_feedback_cutoff_hz, outer_pitch_limit_deg=outer_pitch_limit_deg, fixed_com_trim_deg=fixed_com_trim_deg, adaptive_com_trim_enabled=adaptive_com_trim_enabled, adaptive_com_trim_gain_deg_per_mps_s=adaptive_com_trim_gain_deg_per_mps_s, adaptive_com_trim_limit_deg=adaptive_com_trim_limit_deg, turn_max_sps=turn_max_sps, balance_max_sps=balance_max_sps, pitch_gain=pitch_gain, pitch_rate_gain=pitch_rate_gain, pitch_accel_gain=pitch_accel_gain, planner_max_acceleration_mps2=planner_max_acceleration_mps2, planner_max_deceleration_mps2=planner_max_deceleration_mps2, planner_max_jerk_mps3=planner_max_jerk_mps3, velocity_i_gain_per_s2=velocity_i_gain_per_s2, velocity_i_leak_time_s=velocity_i_leak_time_s, velocity_i_acceleration_limit_mps2=velocity_i_acceleration_limit_mps2)

    @classmethod
    def unpack(cls, data: bytes) -> "ConfigPidValuesPayload":
        return cls.unpack_wire(data)

@dataclass
class SystemTelemetryPayload:
    WIRE_SIZE = 576
    run_id: int
    controller_fault_flags: int
    controller_saturation_flags: int
    imu_timestamp_us: int
    packet_seq: int
    loop_seq: int
    sender_monotonic_ns: int
    active_config_generation: int
    t_sec: float
    age_ms: float
    u_sps: float
    turn_sps: float
    command_saturated: bool
    actuator_fault: bool
    imu: ImuTelemetryPayload
    motors: MotorTelemetryPayload
    attitude: AttitudeTelemetryPayload
    observer: ObserverTelemetryPayload
    balance: BalanceTelemetryPayload
    motion: MotionTelemetryPayload
    active_pid: ConfigPidValuesPayload

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<III4xQQQQQdddd??6x", self.run_id, self.controller_fault_flags, self.controller_saturation_flags, self.imu_timestamp_us, self.packet_seq, self.loop_seq, self.sender_monotonic_ns, self.active_config_generation, self.t_sec, self.age_ms, self.u_sps, self.turn_sps, self.command_saturated, self.actuator_fault))
        item = self.imu
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = ImuTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = ImuTelemetryPayload(**item)
            else:
                item = ImuTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.motors
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = MotorTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = MotorTelemetryPayload(**item)
            else:
                item = MotorTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.attitude
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = AttitudeTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = AttitudeTelemetryPayload(**item)
            else:
                item = AttitudeTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.observer
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = ObserverTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = ObserverTelemetryPayload(**item)
            else:
                item = ObserverTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.balance
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = BalanceTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = BalanceTelemetryPayload(**item)
            else:
                item = BalanceTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.motion
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = MotionTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = MotionTelemetryPayload(**item)
            else:
                item = MotionTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.active_pid
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = ConfigPidValuesPayload(*item)
            elif isinstance(item, dict):
                item = ConfigPidValuesPayload(**item)
            else:
                item = ConfigPidValuesPayload(item)
        data.extend(item.pack_wire())
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SystemTelemetryPayload":
        offset = 0
        run_id, controller_fault_flags, controller_saturation_flags, imu_timestamp_us, packet_seq, loop_seq, sender_monotonic_ns, active_config_generation, t_sec, age_ms, u_sps, turn_sps, command_saturated, actuator_fault = struct.unpack_from("<III4xQQQQQdddd??6x", data, offset)
        offset += struct.calcsize("<III4xQQQQQdddd??6x")
        sub_size = ImuTelemetryPayload.WIRE_SIZE
        imu = ImuTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = MotorTelemetryPayload.WIRE_SIZE
        motors = MotorTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = AttitudeTelemetryPayload.WIRE_SIZE
        attitude = AttitudeTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = ObserverTelemetryPayload.WIRE_SIZE
        observer = ObserverTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = BalanceTelemetryPayload.WIRE_SIZE
        balance = BalanceTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = MotionTelemetryPayload.WIRE_SIZE
        motion = MotionTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = ConfigPidValuesPayload.WIRE_SIZE
        active_pid = ConfigPidValuesPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        return cls(run_id=run_id, controller_fault_flags=controller_fault_flags, controller_saturation_flags=controller_saturation_flags, imu_timestamp_us=imu_timestamp_us, packet_seq=packet_seq, loop_seq=loop_seq, sender_monotonic_ns=sender_monotonic_ns, active_config_generation=active_config_generation, t_sec=t_sec, age_ms=age_ms, u_sps=u_sps, turn_sps=turn_sps, command_saturated=command_saturated, actuator_fault=actuator_fault, imu=imu, motors=motors, attitude=attitude, observer=observer, balance=balance, motion=motion, active_pid=active_pid)

    @classmethod
    def unpack(cls, data: bytes) -> "SystemTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimDisturbancePayload:
    WIRE_SIZE = 56
    kind: int
    reserved0: int
    reserved1: int
    start_s: float
    duration_s: float
    force_n: float
    com_bias_rad: float
    force_n_end: float
    com_bias_rad_end: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<BBH4xdddddd", self.kind, self.reserved0, self.reserved1, self.start_s, self.duration_s, self.force_n, self.com_bias_rad, self.force_n_end, self.com_bias_rad_end))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimDisturbancePayload":
        offset = 0
        kind, reserved0, reserved1, start_s, duration_s, force_n, com_bias_rad, force_n_end, com_bias_rad_end = struct.unpack_from("<BBH4xdddddd", data, offset)
        offset += struct.calcsize("<BBH4xdddddd")
        return cls(kind=kind, reserved0=reserved0, reserved1=reserved1, start_s=start_s, duration_s=duration_s, force_n=force_n, com_bias_rad=com_bias_rad, force_n_end=force_n_end, com_bias_rad_end=com_bias_rad_end)

    @classmethod
    def unpack(cls, data: bytes) -> "SimDisturbancePayload":
        return cls.unpack_wire(data)

@dataclass
class SimJoySegmentPayload:
    WIRE_SIZE = 48
    start_s: float
    duration_s: float
    forward: float
    turn: float
    forward_end: float
    turn_end: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dddddd", self.start_s, self.duration_s, self.forward, self.turn, self.forward_end, self.turn_end))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimJoySegmentPayload":
        offset = 0
        start_s, duration_s, forward, turn, forward_end, turn_end = struct.unpack_from("<dddddd", data, offset)
        offset += struct.calcsize("<dddddd")
        return cls(start_s=start_s, duration_s=duration_s, forward=forward, turn=turn, forward_end=forward_end, turn_end=turn_end)

    @classmethod
    def unpack(cls, data: bytes) -> "SimJoySegmentPayload":
        return cls.unpack_wire(data)

@dataclass
class SimBraceRestEventPayload:
    WIRE_SIZE = 16
    start_s: float
    pitch_deg: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dd", self.start_s, self.pitch_deg))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimBraceRestEventPayload":
        offset = 0
        start_s, pitch_deg = struct.unpack_from("<dd", data, offset)
        offset += struct.calcsize("<dd")
        return cls(start_s=start_s, pitch_deg=pitch_deg)

    @classmethod
    def unpack(cls, data: bytes) -> "SimBraceRestEventPayload":
        return cls.unpack_wire(data)

@dataclass
class SimStartRunPayload:
    WIRE_SIZE = 1288
    run_id: int
    physics_profile: int
    has_physics_override: int
    telemetry_stride: int
    transfer_scenario_index: int
    reserved1: int
    duration_s: float
    initial_pitch_deg: float
    com_angle_offset_rad: float
    total_mass_scale: float
    pitch_inertia_scale: float
    motor_max_force_n: float
    motor_no_load_speed_mps: float
    motor_velocity_damping: float
    motor_tau_s: float
    traction_coefficient: float
    pitch_damping: float
    cart_damping: float
    phase_error_limit_steps: float
    tire_stiffness_n_per_m: float
    tire_damping_n_s_per_m: float
    wheel_equivalent_mass_kg: float
    imu_pitch_lag_s: float
    imu_noise_seed: int
    accel_noise_std_mps2: float
    gyro_noise_std_rad_s: float
    imu_timestamp_jitter_us: float
    imu_sample_loss_rate: float
    accel_bias_mps2: list[float]
    gyro_bias_rad_s: list[float]
    disturbances: list[SimDisturbancePayload]
    joy_segments: list[SimJoySegmentPayload]
    pid_config_path: bytes
    initial_velocity_mps: float
    velocity_estimator_bias_mps: float
    velocity_estimator_bias_drift_mps_per_s: float
    velocity_estimator_scale: float
    velocity_estimator_latency_s: float
    initial_pitch_rate_dps: float
    brace_enabled: int
    brace_reserved0: int
    brace_reserved1: int
    brace_pitch_deg: float
    brace_stiffness_nm_per_rad: float
    brace_damping_nm_s_per_rad: float
    brace_rest_events: list[SimBraceRestEventPayload]
    first_mass_moment_scale: float
    stepper_current_limit_a: float
    stepper_bus_voltage_v: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<IBBHHH4xdddddddddddddddddI4xdddd", self.run_id, self.physics_profile, self.has_physics_override, self.telemetry_stride, self.transfer_scenario_index, self.reserved1, self.duration_s, self.initial_pitch_deg, self.com_angle_offset_rad, self.total_mass_scale, self.pitch_inertia_scale, self.motor_max_force_n, self.motor_no_load_speed_mps, self.motor_velocity_damping, self.motor_tau_s, self.traction_coefficient, self.pitch_damping, self.cart_damping, self.phase_error_limit_steps, self.tire_stiffness_n_per_m, self.tire_damping_n_s_per_m, self.wheel_equivalent_mass_kg, self.imu_pitch_lag_s, self.imu_noise_seed, self.accel_noise_std_mps2, self.gyro_noise_std_rad_s, self.imu_timestamp_jitter_us, self.imu_sample_loss_rate))
        data.extend(struct.pack("<3d", *self.accel_bias_mps2))
        data.extend(struct.pack("<3d", *self.gyro_bias_rad_s))
        for item in self.disturbances:
            if not hasattr(item, 'pack_wire'):
                if isinstance(item, tuple):
                    item = SimDisturbancePayload(*item)
                elif isinstance(item, dict):
                    item = SimDisturbancePayload(**item)
                else:
                    item = SimDisturbancePayload(item)
            data.extend(item.pack_wire())
        for item in self.joy_segments:
            if not hasattr(item, 'pack_wire'):
                if isinstance(item, tuple):
                    item = SimJoySegmentPayload(*item)
                elif isinstance(item, dict):
                    item = SimJoySegmentPayload(**item)
                else:
                    item = SimJoySegmentPayload(item)
            data.extend(item.pack_wire())
        data.extend(struct.pack("<128sddddddBBH4xddd", self.pid_config_path, self.initial_velocity_mps, self.velocity_estimator_bias_mps, self.velocity_estimator_bias_drift_mps_per_s, self.velocity_estimator_scale, self.velocity_estimator_latency_s, self.initial_pitch_rate_dps, self.brace_enabled, self.brace_reserved0, self.brace_reserved1, self.brace_pitch_deg, self.brace_stiffness_nm_per_rad, self.brace_damping_nm_s_per_rad))
        for item in self.brace_rest_events:
            if not hasattr(item, 'pack_wire'):
                if isinstance(item, tuple):
                    item = SimBraceRestEventPayload(*item)
                elif isinstance(item, dict):
                    item = SimBraceRestEventPayload(**item)
                else:
                    item = SimBraceRestEventPayload(item)
            data.extend(item.pack_wire())
        data.extend(struct.pack("<ddd", self.first_mass_moment_scale, self.stepper_current_limit_a, self.stepper_bus_voltage_v))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimStartRunPayload":
        offset = 0
        run_id, physics_profile, has_physics_override, telemetry_stride, transfer_scenario_index, reserved1, duration_s, initial_pitch_deg, com_angle_offset_rad, total_mass_scale, pitch_inertia_scale, motor_max_force_n, motor_no_load_speed_mps, motor_velocity_damping, motor_tau_s, traction_coefficient, pitch_damping, cart_damping, phase_error_limit_steps, tire_stiffness_n_per_m, tire_damping_n_s_per_m, wheel_equivalent_mass_kg, imu_pitch_lag_s, imu_noise_seed, accel_noise_std_mps2, gyro_noise_std_rad_s, imu_timestamp_jitter_us, imu_sample_loss_rate = struct.unpack_from("<IBBHHH4xdddddddddddddddddI4xdddd", data, offset)
        offset += struct.calcsize("<IBBHHH4xdddddddddddddddddI4xdddd")
        accel_bias_mps2 = list(struct.unpack_from("<3d", data, offset))
        offset += struct.calcsize("<3d")
        gyro_bias_rad_s = list(struct.unpack_from("<3d", data, offset))
        offset += struct.calcsize("<3d")
        disturbances = []
        for _ in range(10):
            sub_size = SimDisturbancePayload.WIRE_SIZE
            item = SimDisturbancePayload.unpack_wire(data[offset:offset+sub_size])
            disturbances.append(item)
            offset += sub_size
        joy_segments = []
        for _ in range(4):
            sub_size = SimJoySegmentPayload.WIRE_SIZE
            item = SimJoySegmentPayload.unpack_wire(data[offset:offset+sub_size])
            joy_segments.append(item)
            offset += sub_size
        pid_config_path, initial_velocity_mps, velocity_estimator_bias_mps, velocity_estimator_bias_drift_mps_per_s, velocity_estimator_scale, velocity_estimator_latency_s, initial_pitch_rate_dps, brace_enabled, brace_reserved0, brace_reserved1, brace_pitch_deg, brace_stiffness_nm_per_rad, brace_damping_nm_s_per_rad = struct.unpack_from("<128sddddddBBH4xddd", data, offset)
        offset += struct.calcsize("<128sddddddBBH4xddd")
        brace_rest_events = []
        for _ in range(4):
            sub_size = SimBraceRestEventPayload.WIRE_SIZE
            item = SimBraceRestEventPayload.unpack_wire(data[offset:offset+sub_size])
            brace_rest_events.append(item)
            offset += sub_size
        first_mass_moment_scale, stepper_current_limit_a, stepper_bus_voltage_v = struct.unpack_from("<ddd", data, offset)
        offset += struct.calcsize("<ddd")
        return cls(run_id=run_id, physics_profile=physics_profile, has_physics_override=has_physics_override, telemetry_stride=telemetry_stride, transfer_scenario_index=transfer_scenario_index, reserved1=reserved1, duration_s=duration_s, initial_pitch_deg=initial_pitch_deg, com_angle_offset_rad=com_angle_offset_rad, total_mass_scale=total_mass_scale, pitch_inertia_scale=pitch_inertia_scale, motor_max_force_n=motor_max_force_n, motor_no_load_speed_mps=motor_no_load_speed_mps, motor_velocity_damping=motor_velocity_damping, motor_tau_s=motor_tau_s, traction_coefficient=traction_coefficient, pitch_damping=pitch_damping, cart_damping=cart_damping, phase_error_limit_steps=phase_error_limit_steps, tire_stiffness_n_per_m=tire_stiffness_n_per_m, tire_damping_n_s_per_m=tire_damping_n_s_per_m, wheel_equivalent_mass_kg=wheel_equivalent_mass_kg, imu_pitch_lag_s=imu_pitch_lag_s, imu_noise_seed=imu_noise_seed, accel_noise_std_mps2=accel_noise_std_mps2, gyro_noise_std_rad_s=gyro_noise_std_rad_s, imu_timestamp_jitter_us=imu_timestamp_jitter_us, imu_sample_loss_rate=imu_sample_loss_rate, accel_bias_mps2=accel_bias_mps2, gyro_bias_rad_s=gyro_bias_rad_s, disturbances=disturbances, joy_segments=joy_segments, pid_config_path=pid_config_path, initial_velocity_mps=initial_velocity_mps, velocity_estimator_bias_mps=velocity_estimator_bias_mps, velocity_estimator_bias_drift_mps_per_s=velocity_estimator_bias_drift_mps_per_s, velocity_estimator_scale=velocity_estimator_scale, velocity_estimator_latency_s=velocity_estimator_latency_s, initial_pitch_rate_dps=initial_pitch_rate_dps, brace_enabled=brace_enabled, brace_reserved0=brace_reserved0, brace_reserved1=brace_reserved1, brace_pitch_deg=brace_pitch_deg, brace_stiffness_nm_per_rad=brace_stiffness_nm_per_rad, brace_damping_nm_s_per_rad=brace_damping_nm_s_per_rad, brace_rest_events=brace_rest_events, first_mass_moment_scale=first_mass_moment_scale, stepper_current_limit_a=stepper_current_limit_a, stepper_bus_voltage_v=stepper_bus_voltage_v)

    @classmethod
    def unpack(cls, data: bytes) -> "SimStartRunPayload":
        return cls.unpack_wire(data)

@dataclass
class SimStartAckPayload:
    WIRE_SIZE = 8
    run_id: int
    accepted: int
    status_code: int
    reserved: int

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<IBBH", self.run_id, self.accepted, self.status_code, self.reserved))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimStartAckPayload":
        offset = 0
        run_id, accepted, status_code, reserved = struct.unpack_from("<IBBH", data, offset)
        offset += struct.calcsize("<IBBH")
        return cls(run_id=run_id, accepted=accepted, status_code=status_code, reserved=reserved)

    @classmethod
    def unpack(cls, data: bytes) -> "SimStartAckPayload":
        return cls.unpack_wire(data)

@dataclass
class SimStopRunPayload:
    WIRE_SIZE = 4
    run_id: int

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<I", self.run_id))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimStopRunPayload":
        offset = 0
        run_id = struct.unpack_from("<I", data, offset)[0]
        offset += struct.calcsize("<I")
        return cls(run_id=run_id)

    @classmethod
    def unpack(cls, data: bytes) -> "SimStopRunPayload":
        return cls.unpack_wire(data)

@dataclass
class SimRunDonePayload:
    WIRE_SIZE = 96
    run_id: int
    reason_code: int
    reserved0: int
    reserved1: int
    sample_count: int
    elapsed_s: float
    final_pitch_deg: float
    max_abs_pitch_deg: float
    tail_rms_pitch_deg: float
    tail_rail_fraction: float
    tail_mean_abs_pitch_deg: float
    max_abs_position_m: float
    tail_mean_abs_velocity_mps: float
    max_continuous_saturation_s: float
    actuator_fault_count: int
    controller_fault_flags: int

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<IBBHI4xdddddddddII", self.run_id, self.reason_code, self.reserved0, self.reserved1, self.sample_count, self.elapsed_s, self.final_pitch_deg, self.max_abs_pitch_deg, self.tail_rms_pitch_deg, self.tail_rail_fraction, self.tail_mean_abs_pitch_deg, self.max_abs_position_m, self.tail_mean_abs_velocity_mps, self.max_continuous_saturation_s, self.actuator_fault_count, self.controller_fault_flags))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimRunDonePayload":
        offset = 0
        run_id, reason_code, reserved0, reserved1, sample_count, elapsed_s, final_pitch_deg, max_abs_pitch_deg, tail_rms_pitch_deg, tail_rail_fraction, tail_mean_abs_pitch_deg, max_abs_position_m, tail_mean_abs_velocity_mps, max_continuous_saturation_s, actuator_fault_count, controller_fault_flags = struct.unpack_from("<IBBHI4xdddddddddII", data, offset)
        offset += struct.calcsize("<IBBHI4xdddddddddII")
        return cls(run_id=run_id, reason_code=reason_code, reserved0=reserved0, reserved1=reserved1, sample_count=sample_count, elapsed_s=elapsed_s, final_pitch_deg=final_pitch_deg, max_abs_pitch_deg=max_abs_pitch_deg, tail_rms_pitch_deg=tail_rms_pitch_deg, tail_rail_fraction=tail_rail_fraction, tail_mean_abs_pitch_deg=tail_mean_abs_pitch_deg, max_abs_position_m=max_abs_position_m, tail_mean_abs_velocity_mps=tail_mean_abs_velocity_mps, max_continuous_saturation_s=max_continuous_saturation_s, actuator_fault_count=actuator_fault_count, controller_fault_flags=controller_fault_flags)

    @classmethod
    def unpack(cls, data: bytes) -> "SimRunDonePayload":
        return cls.unpack_wire(data)

@dataclass
class ImuRawPayload:
    WIRE_SIZE = 56
    acc: list[float]
    gyr: list[float]
    timestamp_us: int

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<3d", *self.acc))
        data.extend(struct.pack("<3d", *self.gyr))
        data.extend(struct.pack("<Q", self.timestamp_us))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "ImuRawPayload":
        offset = 0
        acc = list(struct.unpack_from("<3d", data, offset))
        offset += struct.calcsize("<3d")
        gyr = list(struct.unpack_from("<3d", data, offset))
        offset += struct.calcsize("<3d")
        timestamp_us = struct.unpack_from("<Q", data, offset)[0]
        offset += struct.calcsize("<Q")
        return cls(acc=acc, gyr=gyr, timestamp_us=timestamp_us)

    @classmethod
    def unpack(cls, data: bytes) -> "ImuRawPayload":
        return cls.unpack_wire(data)

@dataclass
class SimPlantTelemetryPayload:
    WIRE_SIZE = 64
    plant_pitch_deg: float
    plant_pitch_rate_dps: float
    plant_position_m: float
    plant_velocity_mps: float
    external_force_n: float
    external_com_bias_rad: float
    x_ddot: float
    theta_ddot: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dddddddd", self.plant_pitch_deg, self.plant_pitch_rate_dps, self.plant_position_m, self.plant_velocity_mps, self.external_force_n, self.external_com_bias_rad, self.x_ddot, self.theta_ddot))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimPlantTelemetryPayload":
        offset = 0
        plant_pitch_deg, plant_pitch_rate_dps, plant_position_m, plant_velocity_mps, external_force_n, external_com_bias_rad, x_ddot, theta_ddot = struct.unpack_from("<dddddddd", data, offset)
        offset += struct.calcsize("<dddddddd")
        return cls(plant_pitch_deg=plant_pitch_deg, plant_pitch_rate_dps=plant_pitch_rate_dps, plant_position_m=plant_position_m, plant_velocity_mps=plant_velocity_mps, external_force_n=external_force_n, external_com_bias_rad=external_com_bias_rad, x_ddot=x_ddot, theta_ddot=theta_ddot)

    @classmethod
    def unpack(cls, data: bytes) -> "SimPlantTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimDriveTelemetryPayload:
    WIRE_SIZE = 80
    target_wheel_velocity: float
    actual_wheel_velocity: float
    plant_velocity_error: float
    f_cmd: float
    f_app: float
    phase_error_steps: float
    missed_steps: float
    traction_limit_n: float
    motor_force_limit_n: float
    force_saturated: bool

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddddddddd?7x", self.target_wheel_velocity, self.actual_wheel_velocity, self.plant_velocity_error, self.f_cmd, self.f_app, self.phase_error_steps, self.missed_steps, self.traction_limit_n, self.motor_force_limit_n, self.force_saturated))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimDriveTelemetryPayload":
        offset = 0
        target_wheel_velocity, actual_wheel_velocity, plant_velocity_error, f_cmd, f_app, phase_error_steps, missed_steps, traction_limit_n, motor_force_limit_n, force_saturated = struct.unpack_from("<ddddddddd?7x", data, offset)
        offset += struct.calcsize("<ddddddddd?7x")
        return cls(target_wheel_velocity=target_wheel_velocity, actual_wheel_velocity=actual_wheel_velocity, plant_velocity_error=plant_velocity_error, f_cmd=f_cmd, f_app=f_app, phase_error_steps=phase_error_steps, missed_steps=missed_steps, traction_limit_n=traction_limit_n, motor_force_limit_n=motor_force_limit_n, force_saturated=force_saturated)

    @classmethod
    def unpack(cls, data: bytes) -> "SimDriveTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimMassScaleTelemetryPayload:
    WIRE_SIZE = 24
    total_mass_scale: float
    first_mass_moment_scale: float
    pitch_inertia_scale: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddd", self.total_mass_scale, self.first_mass_moment_scale, self.pitch_inertia_scale))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimMassScaleTelemetryPayload":
        offset = 0
        total_mass_scale, first_mass_moment_scale, pitch_inertia_scale = struct.unpack_from("<ddd", data, offset)
        offset += struct.calcsize("<ddd")
        return cls(total_mass_scale=total_mass_scale, first_mass_moment_scale=first_mass_moment_scale, pitch_inertia_scale=pitch_inertia_scale)

    @classmethod
    def unpack(cls, data: bytes) -> "SimMassScaleTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimPhysicsTelemetryPayload:
    WIRE_SIZE = 104
    motor_max_force_n: float
    motor_no_load_speed_mps: float
    motor_velocity_damping: float
    motor_tau_s: float
    traction_coefficient: float
    pitch_damping: float
    cart_damping: float
    phase_error_limit_steps: float
    tire_stiffness_n_per_m: float
    tire_damping_n_s_per_m: float
    wheel_equivalent_mass_kg: float
    stepper_current_limit_a: float
    stepper_bus_voltage_v: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddddddddddddd", self.motor_max_force_n, self.motor_no_load_speed_mps, self.motor_velocity_damping, self.motor_tau_s, self.traction_coefficient, self.pitch_damping, self.cart_damping, self.phase_error_limit_steps, self.tire_stiffness_n_per_m, self.tire_damping_n_s_per_m, self.wheel_equivalent_mass_kg, self.stepper_current_limit_a, self.stepper_bus_voltage_v))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimPhysicsTelemetryPayload":
        offset = 0
        motor_max_force_n, motor_no_load_speed_mps, motor_velocity_damping, motor_tau_s, traction_coefficient, pitch_damping, cart_damping, phase_error_limit_steps, tire_stiffness_n_per_m, tire_damping_n_s_per_m, wheel_equivalent_mass_kg, stepper_current_limit_a, stepper_bus_voltage_v = struct.unpack_from("<ddddddddddddd", data, offset)
        offset += struct.calcsize("<ddddddddddddd")
        return cls(motor_max_force_n=motor_max_force_n, motor_no_load_speed_mps=motor_no_load_speed_mps, motor_velocity_damping=motor_velocity_damping, motor_tau_s=motor_tau_s, traction_coefficient=traction_coefficient, pitch_damping=pitch_damping, cart_damping=cart_damping, phase_error_limit_steps=phase_error_limit_steps, tire_stiffness_n_per_m=tire_stiffness_n_per_m, tire_damping_n_s_per_m=tire_damping_n_s_per_m, wheel_equivalent_mass_kg=wheel_equivalent_mass_kg, stepper_current_limit_a=stepper_current_limit_a, stepper_bus_voltage_v=stepper_bus_voltage_v)

    @classmethod
    def unpack(cls, data: bytes) -> "SimPhysicsTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimVelocityProvenancePayload:
    WIRE_SIZE = 24
    emitted_step_velocity_sps: float
    synthetic_estimator_velocity_sps: float
    controller_feedback_velocity_sps: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddd", self.emitted_step_velocity_sps, self.synthetic_estimator_velocity_sps, self.controller_feedback_velocity_sps))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimVelocityProvenancePayload":
        offset = 0
        emitted_step_velocity_sps, synthetic_estimator_velocity_sps, controller_feedback_velocity_sps = struct.unpack_from("<ddd", data, offset)
        offset += struct.calcsize("<ddd")
        return cls(emitted_step_velocity_sps=emitted_step_velocity_sps, synthetic_estimator_velocity_sps=synthetic_estimator_velocity_sps, controller_feedback_velocity_sps=controller_feedback_velocity_sps)

    @classmethod
    def unpack(cls, data: bytes) -> "SimVelocityProvenancePayload":
        return cls.unpack_wire(data)

@dataclass
class SimBraceTelemetryPayload:
    WIRE_SIZE = 32
    brace_pitch_deg: float
    brace_penetration_deg: float
    brace_torque_nm: float
    brace_enabled: bool
    brace_contact_active: bool

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<ddd??6x", self.brace_pitch_deg, self.brace_penetration_deg, self.brace_torque_nm, self.brace_enabled, self.brace_contact_active))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimBraceTelemetryPayload":
        offset = 0
        brace_pitch_deg, brace_penetration_deg, brace_torque_nm, brace_enabled, brace_contact_active = struct.unpack_from("<ddd??6x", data, offset)
        offset += struct.calcsize("<ddd??6x")
        return cls(brace_pitch_deg=brace_pitch_deg, brace_penetration_deg=brace_penetration_deg, brace_torque_nm=brace_torque_nm, brace_enabled=brace_enabled, brace_contact_active=brace_contact_active)

    @classmethod
    def unpack(cls, data: bytes) -> "SimBraceTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimRecoveryTelemetryPayload:
    WIRE_SIZE = 2
    recovery_command_active: bool
    fallover_inhibited: bool

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<??", self.recovery_command_active, self.fallover_inhibited))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimRecoveryTelemetryPayload":
        offset = 0
        recovery_command_active, fallover_inhibited = struct.unpack_from("<??", data, offset)
        offset += struct.calcsize("<??")
        return cls(recovery_command_active=recovery_command_active, fallover_inhibited=fallover_inhibited)

    @classmethod
    def unpack(cls, data: bytes) -> "SimRecoveryTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimStepperTelemetryPayload:
    WIRE_SIZE = 40
    stepper_traction_utilization: float
    stepper_accumulated_slip_distance_m: float
    stepper_summed_torque_nm: float
    stepper_accumulated_cycle_slips_left: int
    stepper_accumulated_cycle_slips_right: int
    stepper_voltage_saturated_left: bool
    stepper_voltage_saturated_right: bool

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dddII??6x", self.stepper_traction_utilization, self.stepper_accumulated_slip_distance_m, self.stepper_summed_torque_nm, self.stepper_accumulated_cycle_slips_left, self.stepper_accumulated_cycle_slips_right, self.stepper_voltage_saturated_left, self.stepper_voltage_saturated_right))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimStepperTelemetryPayload":
        offset = 0
        stepper_traction_utilization, stepper_accumulated_slip_distance_m, stepper_summed_torque_nm, stepper_accumulated_cycle_slips_left, stepper_accumulated_cycle_slips_right, stepper_voltage_saturated_left, stepper_voltage_saturated_right = struct.unpack_from("<dddII??6x", data, offset)
        offset += struct.calcsize("<dddII??6x")
        return cls(stepper_traction_utilization=stepper_traction_utilization, stepper_accumulated_slip_distance_m=stepper_accumulated_slip_distance_m, stepper_summed_torque_nm=stepper_summed_torque_nm, stepper_accumulated_cycle_slips_left=stepper_accumulated_cycle_slips_left, stepper_accumulated_cycle_slips_right=stepper_accumulated_cycle_slips_right, stepper_voltage_saturated_left=stepper_voltage_saturated_left, stepper_voltage_saturated_right=stepper_voltage_saturated_right)

    @classmethod
    def unpack(cls, data: bytes) -> "SimStepperTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class SimulatorTelemetryPayload:
    WIRE_SIZE = 960
    system: SystemTelemetryPayload
    seed: int
    plant: SimPlantTelemetryPayload
    drive: SimDriveTelemetryPayload
    mass_scale: SimMassScaleTelemetryPayload
    physics: SimPhysicsTelemetryPayload
    velocity: SimVelocityProvenancePayload
    brace: SimBraceTelemetryPayload
    recovery: SimRecoveryTelemetryPayload
    stepper: SimStepperTelemetryPayload

    def pack_wire(self) -> bytes:
        data = bytearray()
        item = self.system
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SystemTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SystemTelemetryPayload(**item)
            else:
                item = SystemTelemetryPayload(item)
        data.extend(item.pack_wire())
        data.extend(struct.pack("<I4x", self.seed))
        item = self.plant
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimPlantTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SimPlantTelemetryPayload(**item)
            else:
                item = SimPlantTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.drive
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimDriveTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SimDriveTelemetryPayload(**item)
            else:
                item = SimDriveTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.mass_scale
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimMassScaleTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SimMassScaleTelemetryPayload(**item)
            else:
                item = SimMassScaleTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.physics
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimPhysicsTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SimPhysicsTelemetryPayload(**item)
            else:
                item = SimPhysicsTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.velocity
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimVelocityProvenancePayload(*item)
            elif isinstance(item, dict):
                item = SimVelocityProvenancePayload(**item)
            else:
                item = SimVelocityProvenancePayload(item)
        data.extend(item.pack_wire())
        item = self.brace
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimBraceTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SimBraceTelemetryPayload(**item)
            else:
                item = SimBraceTelemetryPayload(item)
        data.extend(item.pack_wire())
        item = self.recovery
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimRecoveryTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SimRecoveryTelemetryPayload(**item)
            else:
                item = SimRecoveryTelemetryPayload(item)
        data.extend(item.pack_wire())
        data.extend(struct.pack("<6x"))
        item = self.stepper
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = SimStepperTelemetryPayload(*item)
            elif isinstance(item, dict):
                item = SimStepperTelemetryPayload(**item)
            else:
                item = SimStepperTelemetryPayload(item)
        data.extend(item.pack_wire())
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "SimulatorTelemetryPayload":
        offset = 0
        sub_size = SystemTelemetryPayload.WIRE_SIZE
        system = SystemTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        seed = struct.unpack_from("<I4x", data, offset)[0]
        offset += struct.calcsize("<I4x")
        sub_size = SimPlantTelemetryPayload.WIRE_SIZE
        plant = SimPlantTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = SimDriveTelemetryPayload.WIRE_SIZE
        drive = SimDriveTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = SimMassScaleTelemetryPayload.WIRE_SIZE
        mass_scale = SimMassScaleTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = SimPhysicsTelemetryPayload.WIRE_SIZE
        physics = SimPhysicsTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = SimVelocityProvenancePayload.WIRE_SIZE
        velocity = SimVelocityProvenancePayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = SimBraceTelemetryPayload.WIRE_SIZE
        brace = SimBraceTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        sub_size = SimRecoveryTelemetryPayload.WIRE_SIZE
        recovery = SimRecoveryTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        struct.unpack_from("<6x", data, offset)
        offset += struct.calcsize("<6x")
        sub_size = SimStepperTelemetryPayload.WIRE_SIZE
        stepper = SimStepperTelemetryPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        return cls(system=system, seed=seed, plant=plant, drive=drive, mass_scale=mass_scale, physics=physics, velocity=velocity, brace=brace, recovery=recovery, stepper=stepper)

    @classmethod
    def unpack(cls, data: bytes) -> "SimulatorTelemetryPayload":
        return cls.unpack_wire(data)

@dataclass
class JoystickCommandPayload:
    WIRE_SIZE = 16
    forward: float
    turn: float

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<dd", self.forward, self.turn))
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "JoystickCommandPayload":
        offset = 0
        forward, turn = struct.unpack_from("<dd", data, offset)
        offset += struct.calcsize("<dd")
        return cls(forward=forward, turn=turn)

    @classmethod
    def unpack(cls, data: bytes) -> "JoystickCommandPayload":
        return cls.unpack_wire(data)

@dataclass
class PidConfigOverridePayload:
    WIRE_SIZE = 160
    request_id: int
    reserved: int
    values: ConfigPidValuesPayload

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<II", self.request_id, self.reserved))
        item = self.values
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = ConfigPidValuesPayload(*item)
            elif isinstance(item, dict):
                item = ConfigPidValuesPayload(**item)
            else:
                item = ConfigPidValuesPayload(item)
        data.extend(item.pack_wire())
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "PidConfigOverridePayload":
        offset = 0
        request_id, reserved = struct.unpack_from("<II", data, offset)
        offset += struct.calcsize("<II")
        sub_size = ConfigPidValuesPayload.WIRE_SIZE
        values = ConfigPidValuesPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        return cls(request_id=request_id, reserved=reserved, values=values)

    @classmethod
    def unpack(cls, data: bytes) -> "PidConfigOverridePayload":
        return cls.unpack_wire(data)

@dataclass
class PidConfigStatusPayload:
    WIRE_SIZE = 160
    request_id: int
    accepted: int
    result_code: int
    reserved: int
    values: ConfigPidValuesPayload

    def pack_wire(self) -> bytes:
        data = bytearray()
        data.extend(struct.pack("<IBBH", self.request_id, self.accepted, self.result_code, self.reserved))
        item = self.values
        if not hasattr(item, 'pack_wire'):
            if isinstance(item, tuple):
                item = ConfigPidValuesPayload(*item)
            elif isinstance(item, dict):
                item = ConfigPidValuesPayload(**item)
            else:
                item = ConfigPidValuesPayload(item)
        data.extend(item.pack_wire())
        return bytes(data)

    def pack(self) -> bytes:
        return self.pack_wire()

    @classmethod
    def unpack_wire(cls, data: bytes) -> "PidConfigStatusPayload":
        offset = 0
        request_id, accepted, result_code, reserved = struct.unpack_from("<IBBH", data, offset)
        offset += struct.calcsize("<IBBH")
        sub_size = ConfigPidValuesPayload.WIRE_SIZE
        values = ConfigPidValuesPayload.unpack_wire(data[offset:offset+sub_size])
        offset += sub_size
        return cls(request_id=request_id, accepted=accepted, result_code=result_code, reserved=reserved, values=values)

    @classmethod
    def unpack(cls, data: bytes) -> "PidConfigStatusPayload":
        return cls.unpack_wire(data)

MESSAGE_BY_ID = {
    MsgId.PhysicsTick: PhysicsTickPayload,
    MsgId.MotorTargets: MotorTargetsPayload,
    MsgId.SystemTelemetry: SystemTelemetryPayload,
    MsgId.SimStartRun: SimStartRunPayload,
    MsgId.SimStartAck: SimStartAckPayload,
    MsgId.SimStopRun: SimStopRunPayload,
    MsgId.SimRunDone: SimRunDonePayload,
    MsgId.ImuRawData: ImuRawPayload,
    MsgId.SimulatorTelemetry: SimulatorTelemetryPayload,
    MsgId.ExternalJoystickCommand: JoystickCommandPayload,
    MsgId.PidConfigOverride: PidConfigOverridePayload,
    MsgId.PidConfigStatus: PidConfigStatusPayload,
}

PAYLOAD_SIZE_BY_ID = {
    MsgId.PhysicsTick: 16,
    MsgId.MotorTargets: 16,
    MsgId.SystemTelemetry: 576,
    MsgId.SimStartRun: 1288,
    MsgId.SimStartAck: 8,
    MsgId.SimStopRun: 4,
    MsgId.SimRunDone: 96,
    MsgId.ImuRawData: 56,
    MsgId.SimulatorTelemetry: 960,
    MsgId.ExternalJoystickCommand: 16,
    MsgId.PidConfigOverride: 160,
    MsgId.PidConfigStatus: 160,
}

PROTOCOL_HASH = "d297f6d60efb1cc7"
