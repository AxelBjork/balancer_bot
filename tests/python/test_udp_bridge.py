import time
import math

from generated_balancer import BalancerMsgId, ImuRawPayload, PhysicsTickPayload, SystemTelemetryPayload


def receive_telemetry_for_tick(udp, timestamp_us: int) -> SystemTelemetryPayload:
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        msg_id, payload_bytes = udp.recv(timeout=1.0)
        if msg_id == int(BalancerMsgId.SystemTelemetry):
            sample = SystemTelemetryPayload.unpack(payload_bytes)
            if sample.sender_monotonic_ns == timestamp_us * 1000:
                return sample
    raise AssertionError(f"No controller telemetry for tick {timestamp_us}")


def test_udp_bridge_accepts_raw_imu_data_for_control_telemetry(fresh_udp):
    udp = fresh_udp
    pitch_rad = 0.125
    start_us = time.monotonic_ns() // 1000

    # Rotate over 400 ms with a matching gyro signal, then hold. An accel-only
    # discontinuity is intentionally rejected because horizontal specific
    # force is indistinguishable from tilt on the balancing robot.
    ramp_samples = 160
    ramp_duration_s = ramp_samples * 0.0025
    for i in range(320):
        timestamp_us = start_us + (i + 1) * 2500
        progress = min(1.0, (i + 1) / ramp_samples)
        sample_pitch_rad = pitch_rad * progress
        pitch_rate_rad_s = pitch_rad / ramp_duration_s if i < ramp_samples else 0.0
        sample = ImuRawPayload(
            acc=[
                -9.81 * math.sin(sample_pitch_rad),
                0.0,
                -9.81 * math.cos(sample_pitch_rad),
            ],
            gyr=[0.0, pitch_rate_rad_s, 0.0],
            timestamp_us=timestamp_us,
        )
        udp.send(BalancerMsgId.ImuRawData, sample.pack())
        udp.send(BalancerMsgId.PhysicsTick, PhysicsTickPayload(dt_s=0.0025, timestamp_us=timestamp_us).pack())

        # Synchronize on the controller clock. A short wall-time drain after
        # the full burst can leave the reader partway through the ramp.
        latest = receive_telemetry_for_tick(udp, timestamp_us)

    assert latest.run_id != 0
    assert latest.packet_seq > 0
    assert latest.loop_seq > 0
    assert latest.sender_monotonic_ns == timestamp_us * 1000
    assert math.isclose(latest.attitude.pitch_deg, math.degrees(pitch_rad), abs_tol=0.35)
    assert math.isclose(latest.imu.raw_acc_pitch_deg, math.degrees(pitch_rad), abs_tol=1e-4)
