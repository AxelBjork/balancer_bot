import hashlib
import json
import subprocess
from copy import deepcopy
from dataclasses import asdict, replace
from pathlib import Path

import pandas as pd
import pytest

from tools.benchmark_simulator import (
    ROOT,
    SAMPLE_HZ,
    SUITES,
    Case,
    VibrationCase,
    cases,
    check_symmetry,
    compare,
    evaluate,
    report,
    settling_time,
)
from tools.telemetry_analysis.frames import band_rms_equivalent

AUTHORITY_PID = ROOT / "tests/data/stepper_authority_pid.conf"
CENTERED_PID = ROOT / "build/sim/centered.pid.conf"


def run_case(case: Case, directory: Path, pid=CENTERED_PID):
    return case.run(ROOT / "build/balancer_benchmark", pid, directory / case.name)


def test_acceptance_inputs_match_frozen_v1():
    baseline = json.loads((ROOT / "tests/data/stepper_acceptance_v1/summary.json").read_text())
    assert baseline["sample_hz"] == SAMPLE_HZ
    assert baseline["pid_sha256"] == hashlib.sha256(AUTHORITY_PID.read_bytes()).hexdigest()
    assert {name: r["case"] for name, r in baseline["results"].items()} == {
        c.name: asdict(c) for c in cases("acceptance")
    }


@pytest.mark.parametrize("suite", SUITES)
def test_matrix_has_signed_pairs_and_distinct_actuator_and_control_runs(suite):
    matrix = list(cases(suite))
    by_name = {c.name: c for c in matrix}
    assert len(by_name) == len(matrix)
    for case in matrix:
        if case.name.endswith("_pos"):
            other = by_name[case.name.removesuffix("_pos") + "_neg"]
            assert other.speed == -case.speed
            assert other.brace_deg == -case.brace_deg
            assert other.com_deg == case.com_deg
            assert other.force_n == -case.force_n
            assert other.traction == case.traction
            assert other.actuator_ramp_mps2 == case.actuator_ramp_mps2
    if suite == "acceptance":
        assert len(matrix) == 50
        assert all(c.mode not in {"actuator", "direct_brace"} and not c.runup_sps for c in matrix)
        assert all(abs(c.speed) <= c.drive_cap_mps == 1.5 for c in matrix)
        assert {abs(c.brace_deg) for c in matrix if c.brace_deg} == set(range(64, 70))
        assert by_name["drive_noise_pos"].speed == by_name["reverse_full_pos"].speed == 1.5
    elif suite == "envelope":
        for mode in ("drive", "actuator"):
            assert {1.5, 1.8, 2.0} <= {c.speed for c in matrix if c.mode == mode}
    elif suite == "target":
        assert all(abs(c.speed) <= c.drive_cap_mps == 1.5 for c in matrix)
        assert by_name["reverse_full_pos"].speed == 1.5
    elif suite == "recovery":
        assert all(c.runup_sps == 0 for c in matrix)
        assert {abs(c.brace_deg) for c in matrix} == set(range(64, 70))
    elif suite == "vibration":
        assert all(isinstance(c, VibrationCase) and c.drive_cap_mps == 0 for c in matrix)
        assert len(matrix) == 7 * (1 + 6 * 3)
        for case in matrix:
            assert (case.gyro_hz == 0) == (case.gyro_rms_dps == 0)
            assert (case.release_s - 2) * case.gyro_hz % 1 == 0
    else:
        assert {c.traction for c in matrix} == {0.5, 1.0}
        assert all(c.mode == "actuator" for c in matrix)


def test_vibration_benchmark_is_opt_in_and_repeatable(tmp_path):
    base = Case("base", "balance", duration_s=8, release_s=5)
    quiet = VibrationCase(**asdict(base))
    # Check injection away from the locked notch, then compare the same input at its center.
    tone = replace(quiet, name="tone", gyro_hz=20, gyro_rms_dps=15)
    original = run_case(base, tmp_path)
    run_case(replace(quiet, name="quiet"), tmp_path)
    baseline = (tmp_path / "base/timeline.csv").read_bytes()
    assert (tmp_path / "quiet/timeline.csv").read_bytes() == baseline
    frame = run_case(tone, tmp_path)
    repeat = run_case(replace(tone, name="repeat"), tmp_path)
    pd.testing.assert_frame_equal(frame, repeat, check_exact=True)
    # CSV inference gives all-zero columns integer dtype on a perfectly still plant.
    pd.testing.assert_frame_equal(
        frame[frame.t_sec < 2], original[original.t_sec < 2], check_dtype=False, check_exact=True
    )
    result = evaluate(tone, frame)
    assert result["metrics"]["hold_rate_rms_dps"] > 5
    notched = replace(tone, name="notched", gyro_hz=14)
    rejected = run_case(notched, tmp_path)
    # Measure at the injected frequency after the onset transient. Total RMS
    # includes the plant's own low-speed rocking even with a quiet gyro.
    for signal in ("pitch_rate_dps", "plant_pitch_rate_dps"):
        hold = rejected[rejected.t_sec.between(3, 5, inclusive="left")]
        assert band_rms_equivalent(hold, signal, 13, 15)["rms"] < 1.0
    assert "Isolated pitch gyro tones" in report({"tone": result}, None)
    frame.loc[frame.t_sec.between(2, 3), "actuator_saturation_flags"] = 1
    frame.loc[frame.t_sec == 4, "pitch_rate_dps"] = -80
    assert {"pitch_rate", "slew_duty"} <= set(evaluate(tone, frame)["failures"])


@pytest.mark.parametrize("hz,rms", [(200, 1), (10, -1), (0, 1)])
def test_vibration_rejects_invalid_tones(tmp_path, hz, rms):
    with pytest.raises(subprocess.CalledProcessError):
        run_case(VibrationCase("invalid", "balance", gyro_hz=hz, gyro_rms_dps=rms), tmp_path)


@pytest.mark.parametrize("hz,rms", [(14, 30), (14, 60), (33, 18)])
def test_vibration_rough_drive_in_both_directions(tmp_path, hz, rms):
    results = {}
    for case in cases("vibration"):
        if (case.gyro_hz, case.gyro_rms_dps, case.mode, abs(case.speed)) == (hz, rms, "drive", 0.4):
            results[case.name] = evaluate(case, run_case(case, tmp_path, ROOT / "pid.conf"))
    assert len(results) == 2
    check_symmetry(results)
    for result in results.values():
        assert not result["failures"], result


def acceptance_groups():
    groups = {}
    for case in cases("acceptance"):
        name = case.name.removesuffix("_pos").removesuffix("_neg")
        groups.setdefault(name, []).append(case)
    return [pytest.param(group, id=name) for name, group in groups.items()]


@pytest.mark.parametrize("group", acceptance_groups())
def test_electrical_acceptance(tmp_path, group):
    results = {}
    for case in group:
        frame = run_case(case, tmp_path, AUTHORITY_PID)
        result = evaluate(case, frame)
        results[case.name] = result
        if case.brace_deg:
            assert_controller_runup(case, frame, result)
        elif case.speed:
            m = result["metrics"]
            assert frame.active_drive_max_velocity_mps.max() == 1.5
            assert m["peak_slewed_sps"] < 48000
            assert m["peak_reference_jerk_mps3"] <= 4.0 + 1e-8
            if abs(case.speed) == 1.5:
                assert m["voltage_limit_fraction"] > 0
                if case.mode in ("drive", "reverse") and not case.com_deg and not case.force_n:
                    # Brakes to 0 in ~1.5 s; allow margin for the ~0.025 m/s residual ripple
                    # shifting the exact settling crossing under +/-500 deg/s gyro quantization.
                    assert m["stop_s"] < 5.5
            elif abs(case.speed) == 0.05:
                assert m["tracking"] > 0.85
            if case.com_deg and abs(case.speed) == 0.1:
                assert m["tail_com_rms_deg"] < 0.6
    check_symmetry(results)
    for name, result in results.items():
        assert not result["failures"], (name, result["failures"], result["metrics"])


def assert_controller_runup(case, frame, result):
    sign = 1 if case.brace_deg > 0 else -1
    assert frame[frame.t_sec < 10].left_target_sps.abs().max() == 0
    assert abs(result["metrics"]["entry_mps"]) < 0.001
    catch = result["events_s"]["catch_command"]
    assert catch == pytest.approx(10.46)
    ramp = frame[(frame.t_sec >= 10) & (frame.t_sec < catch)]
    assert ramp.brace_contact_active.all()
    assert ramp.left_target_sps.tolist() == pytest.approx(ramp.u_sps.tolist())
    assert ramp.right_target_sps.tolist() == pytest.approx(ramp.u_sps.tolist())
    assert (sign * ramp.u_sps).min() == pytest.approx(-36000)
    assert ramp.velocity_i_acceleration_mps2.abs().max() == 0
    assert sign * result["metrics"]["launch_mps"] < -1.4
    assert catch < result["events_s"]["brace_release"] < 11
    assert result["metrics"]["upright_s"] < 1
    assert result["metrics"]["travel_span_m"] < 1


def test_bias_uses_gravity_equilibrium_and_retains_body_pitch(tmp_path):
    case = next(c for c in cases() if c.name == "bias_-1.5_0.1_pos")
    frame = run_case(case, tmp_path, AUTHORITY_PID)
    tail = frame.t_sec >= case.duration_s - 2
    frame.loc[tail, "plant_pitch_deg"] = -case.com_deg
    result = evaluate(case, frame)
    assert result["metrics"]["tail_rms_pitch_deg"] == pytest.approx(1.5)
    assert result["metrics"]["tail_com_rms_deg"] == 0
    assert "pitch_unsettled" not in result["failures"]
    frame.loc[tail, "plant_pitch_deg"] = 0
    assert "pitch_unsettled" in evaluate(case, frame)["failures"]


def test_full_speed_checks_both_legs_and_braking(tmp_path):
    case = next(c for c in cases() if c.name == "reverse_full_pos")
    frame = run_case(case, tmp_path, AUTHORITY_PID)
    frame.loc[frame.t_sec.between(6, 9), "plant_velocity_mps"] = 1.4
    frame.loc[frame.t_sec.between(14, 16.99), "plant_velocity_mps"] = -1.4
    frame.loc[frame.t_sec >= case.release_s, "plant_position_m"] -= 1.5
    frame.loc[frame.t_sec.between(21, 22), "plant_velocity_mps"] = 0.2
    failures = evaluate(case, frame)["failures"]
    assert {"initial_tracking", "tracking", "braking_distance", "slow_stop", "rebound"} <= set(
        failures
    )


def test_grip_is_independent_of_motor_slew(tmp_path):
    results = {}
    for case in cases("limits"):
        if case.name in {"grip_1_4_pos", "grip_0.5_4_pos"}:
            results[case.traction] = evaluate(case, run_case(case, tmp_path))
    assert not results[1.0]["failures"]
    events = results[0.5]["events_s"]
    assert events["slew_limit"] is None
    assert events["wheel_slip"] < events["cycle_slip"]
    assert "wheel_slip" in results[0.5]["failures"]


def test_high_speed_uses_plant_truth_and_compares_baselines(tmp_path):
    results = {}
    for case in (Case("drive_pos", "drive", 1.5), Case("drive_neg", "drive", -1.5)):
        frame = run_case(case, tmp_path)
        assert frame.active_drive_max_velocity_mps.max() == pytest.approx(1.5)
        assert frame.stepper_summed_torque_nm.abs().max() > 0
        frame["velocity_feedback_estimate_mps"] = 0.0
        result = evaluate(case, frame)
        assert result["metrics"]["tracking"] > 0.85
        assert result["metrics"]["stop_excursion_m"] > 0
        assert result["metrics"]["hold_mps"] * case.speed > 0
        assert result["first_fault_s"] is None
        results[case.name] = result
    check_symmetry(results)
    baseline = deepcopy(results)
    assert results["drive_pos"]["metrics"]["asymmetry"] < 0.01
    hold = frame.t_sec.between(11, 14, inclusive="left")
    frame.loc[hold, "plant_velocity_mps"] += (frame.loc[hold, "t_sec"] >= 12.5) * 0.2 - 0.1
    assert "hold_variation" in evaluate(case, frame)["failures"]
    results["drive_neg"]["metrics"]["tracking"] -= 0.2
    check_symmetry(results)
    compare(results, baseline)
    assert results["drive_pos"]["new_failures"] == ["asymmetry"]
    assert results["drive_neg"]["delta"]["tracking"] == pytest.approx(-0.2)
    assert "Regression" in report(results, True)
    with pytest.raises(ValueError, match="discontinuous"):
        evaluate(case, frame.drop(index=100))
    baseline["drive_pos"]["case"]["speed"] = 1.0
    with pytest.raises(ValueError, match="scenario differs"):
        compare(results, baseline)


def test_cycle_slip_invalidates_apparent_stop(tmp_path):
    case = Case("actuator", "actuator", 1.5)
    frame = run_case(case, tmp_path)
    assert frame.plant_pitch_deg.abs().max() == 0
    assert frame.left_slewed_sps.max() > 36000
    assert evaluate(case, frame)["metrics"]["tracking"] == pytest.approx(1, abs=0.01)
    frame.loc[frame.t_sec >= 6, "stepper_accumulated_cycle_slips_right"] = 1
    frame.loc[frame.t_sec >= 7, "controller_fault_flags"] = 8
    result = evaluate(case, frame)
    assert result["first_fault_s"] == 6
    assert result["failures"][:2] == ["cycle_slip", "controller_fault"]
    assert "stop_excursion_m" not in result["metrics"]
    assert "tracking" not in result["metrics"]


@pytest.mark.parametrize("side", ["pos", "neg"])
def test_releasing_during_runup_inhibits_reversal(tmp_path, side):
    case = Case(
        f"abort_{side}",
        "brace",
        brace_deg=67 if side == "pos" else -67,
        drive_cap_mps=1.5,
        release_s=10.25,
        duration_s=12,
    )
    frame = run_case(case, tmp_path, AUTHORITY_PID)
    assert (frame.u_sps * case.brace_deg < 0).any()
    after = frame[frame.t_sec >= case.release_s]
    assert after.controller_fault_flags.ne(0).all()
    assert after.left_target_sps.eq(0).all()
    assert after.right_target_sps.eq(0).all()
    assert after.left_slewed_sps.iloc[-1] == 0


@pytest.mark.parametrize("suite, pid", [("envelope", CENTERED_PID), ("target", AUTHORITY_PID)])
@pytest.mark.parametrize("side", ["pos", "neg"])
def test_momentum_fixture_preserves_motion_at_handoff(tmp_path, suite, pid, side):
    case = next(c for c in cases(suite) if c.name == f"brace_32000_{side}")
    if suite == "envelope":
        # Keep the fixed 0.06 brace-hold stick at its historical ~0.003 m/s scale.
        case = replace(case, drive_cap_mps=0.3)
    sign = 1 if side == "pos" else -1
    frame = run_case(case, tmp_path, pid)
    prep = frame[frame.t_sec < 10]
    assert prep.u_sps.abs().max() == 0
    assert prep.left_target_sps.iloc[-1] * sign == -32000
    assert prep.plant_velocity_mps.iloc[-1] * sign < -1.0
    handoff = frame[frame.t_sec == 10].iloc[0]
    assert handoff.u_sps * sign > 0
    assert handoff.plant_velocity_mps * sign < -1.0
    result = evaluate(case, frame)
    assert not result["failures"]
    assert result["events_s"]["stable_recovery"] > 10
    assert 0 < result["metrics"]["upright_s"] < 1.5


def test_settling_ignores_isolated_vibration_but_requires_sustained_stop():
    t = pd.Series(range(3 * SAMPLE_HZ)) / SAMPLE_HZ
    speed = (t < 1).astype(float)
    expected = settling_time(t, speed, 0.5, 3)
    # The first zero at 1 s counts as sample one of the 40-sample window.
    assert expected == pytest.approx(0.5 + 39 / SAMPLE_HZ)
    speed[t == 2] = 0.03
    assert settling_time(t, speed, 0.5, 3) == expected
    speed[t >= 2.8] = 0.03
    assert settling_time(t, speed, 0.5, 3) is None


def test_comparison_distinguishes_changed_timeline_from_new_failure():
    baseline = {"example": {"case": {}, "metrics": {}, "failures": [], "timeline_sha256": "a"}}
    candidate = deepcopy(baseline)
    compare(candidate, baseline)
    assert candidate["example"]["identical_timeline"]
    candidate["example"]["timeline_sha256"] = "b"
    compare(candidate, baseline)
    assert not candidate["example"]["identical_timeline"]
    assert not candidate["example"]["new_failures"]


def test_root_pid_drive_pair_tracks_without_creep(tmp_path):
    results = {}
    for case in (
        Case("root_drive_pos", "drive", 0.3, drive_cap_mps=0.0),
        Case("root_drive_neg", "drive", -0.3, drive_cap_mps=0.0),
    ):
        frame = run_case(case, tmp_path, CENTERED_PID)
        assert frame.active_drive_max_velocity_mps.max() == pytest.approx(1.0)
        results[case.name] = evaluate(case, frame)
    check_symmetry(results)
    for name, result in results.items():
        assert not result["failures"], (name, result["failures"], result["metrics"])
