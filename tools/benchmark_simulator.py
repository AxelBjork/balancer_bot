"""Run the offline StepperPhaseElectrical acceptance matrix and compare two runs."""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tests.python.support.run_artifacts import (
    summarize_frame,
    write_metadata_json,
    write_summary_json,
)
from tools.analyze_recovery import analyze_recovery
from tools.telemetry_analysis.frames import band_rms_equivalent, read_telemetry_csv
from tools.telemetry_analysis.stepper_geometry import METERS_PER_STEP

SAMPLE_HZ = 400
TARGET_MPS = 1.5


@dataclass(frozen=True)
class Case:
    name: str
    mode: str
    speed: float = 0.0
    com_deg: float = 0.0
    force_n: float = 0.0
    push_s: float = 11.5
    duration_s: float = 25.0
    release_s: float = 14.0
    brace_deg: float = 0.0
    runup_sps: float = 0.0
    drive_cap_mps: float = 0.0
    traction: float = 1.0
    actuator_ramp_mps2: float = 0.25

    def arguments(self):
        return (
            self.mode,
            self.speed,
            self.com_deg,
            self.force_n,
            self.push_s,
            self.duration_s,
            self.release_s,
            self.brace_deg,
            self.runup_sps,
            self.drive_cap_mps,
            self.traction,
            self.actuator_ramp_mps2,
        )

    def run(self, binary: Path, pid: Path, directory: Path) -> pd.DataFrame:
        directory.mkdir()
        csv = directory / "timeline.csv"
        subprocess.run([binary, pid, csv, *map(str, self.arguments())], check=True)
        return read_telemetry_csv(csv)


@dataclass(frozen=True)
class VibrationCase(Case):
    gyro_hz: float = 0.0
    gyro_rms_dps: float = 0.0

    def arguments(self):
        return (*super().arguments(), self.gyro_hz, self.gyro_rms_dps)


SUITES = ("acceptance", "target", "recovery", "limits", "envelope", "vibration")


def signed_pairs(prototypes):
    """Mirror commands, pushes and brace angles while keeping the same physical plant."""
    for case in prototypes:
        yield replace(case, name=f"{case.name}_pos")
        yield replace(
            case,
            name=f"{case.name}_neg",
            speed=-case.speed,
            brace_deg=-case.brace_deg,
            force_n=-case.force_n,
        )


def cases(suite="target"):
    if suite not in SUITES:
        raise ValueError(f"Unknown suite: {suite}")
    if suite == "vibration":
        yield from vibration_cases()
        return
    if suite == "limits":
        yield from signed_pairs(limit_cases())
        return
    if suite == "recovery":
        yield from signed_pairs(recovery_cases(stress=True))
        return
    cap = 0 if suite == "envelope" else TARGET_MPS
    yield Case("neutral", "balance", duration_s=30, drive_cap_mps=cap)
    yield Case("neutral_noise", "noise", duration_s=30, drive_cap_mps=cap)
    for case in signed_pairs(motion_cases(suite)):
        yield replace(case, drive_cap_mps=cap)
    if suite == "acceptance":
        yield from signed_pairs(recovery_cases(stress=False))


def vibration_cases():
    # Rounded raw gyro band RMS from run 3544156831. See simulator_behavioral_matrix.md.
    # A single tone concentrates the band energy. Never stack these profiles.
    modes = ((14, 30), (20, 20), (30, 20), (33, 18), (37, 12), (48, 6))
    profiles = [(0, 0)] + [(hz, rms * scale) for hz, rms in modes for scale in (0.5, 1, 2)]
    for hz, rms in profiles:
        name = f"{hz}Hz_{rms:g}dps" if hz else "quiet"
        # Match the measured assembly and leave the production drive cap in force.
        base = VibrationCase(name, "balance", com_deg=3.7, gyro_hz=hz, gyro_rms_dps=rms)
        yield base
        yield from signed_pairs([
            replace(base, name=f"{name}_drive_{speed:g}", mode="drive", speed=speed)
            for speed in (0.4, 0.65)
        ])
        reverse = replace(base, name=f"{name}_reverse", mode="reverse", speed=0.4, release_s=17)
        yield from signed_pairs([reverse])


def limit_cases():
    for grip in (1.0, 0.5):
        for ramp in (1, 4, 8, 0):
            yield Case(
                f"grip_{grip:g}_{ramp or 'step'}",
                "actuator",
                TARGET_MPS,
                traction=grip,
                actuator_ramp_mps2=ramp,
            )


def recovery_cases(stress):
    base = Case("rest_67", "brace", duration_s=23, brace_deg=67, drive_cap_mps=TARGET_MPS)
    for angle in range(64, 70):
        yield replace(base, name=f"rest_{angle}", brace_deg=angle)
    yield replace(base, name="short_hold", release_s=11)
    yield replace(base, name="noise", mode="brace_noise")
    if stress:
        yield replace(base, name="reduced_grip", traction=0.5)
        for offset in (-1.5, 1.5):
            yield replace(base, name=f"bias_{offset:+g}", com_deg=offset)


def motion_cases(suite):
    envelope = suite == "envelope"
    yield Case("push", "balance", force_n=0.5, push_s=3)
    speeds = (0.05, 0.15, 0.5, 1.0, TARGET_MPS)
    for speed in speeds + ((1.65, 1.8, 2.0) if envelope else ()):
        yield Case(f"drive_{speed:g}", "drive", speed)
    yield Case("ramp", "ramp", 0.5)
    yield Case("reverse", "reverse", 0.3, release_s=17)
    if not envelope:
        yield Case("reverse_full", "reverse", TARGET_MPS, release_s=17)
        yield Case("reduced_grip", "drive", TARGET_MPS, traction=0.5)
    yield Case("moving_push", "drive", TARGET_MPS, force_n=-0.5)
    for offset in (-1.5, 1.5):
        for speed in (0.1, 1.8 if envelope else TARGET_MPS):
            yield Case(f"bias_{offset:+g}_{speed:g}", "drive", speed, offset)
    if suite == "acceptance":
        yield Case("drive_noise", "drive_noise", TARGET_MPS)
        return
    # Retain the original diagnostic fixtures for baseline comparisons.
    for speed in ((1.5, 1.8, 2.0) if envelope else (TARGET_MPS,)):
        yield Case(f"actuator_{speed:g}", "actuator", speed)
    for prep in (0, 32000):
        yield Case(
            f"brace_{prep}",
            "direct_brace" if envelope and not prep else "brace",
            duration_s=23,
            release_s=23 if envelope else 14,
            brace_deg=67,
            runup_sps=prep,
        )


def first_time(frame, mask):
    times = frame.loc[mask, "t_sec"]
    return None if times.empty else float(times.iloc[0])


def settling_time(t, speed, start, end, target=0.0, tolerance=0.02):
    """Time to sustained 100 ms RMS tracking with 250 ms confirmation."""
    squared_error = (speed - target).pow(2)
    outside = squared_error.rolling(SAMPLE_HZ // 10).mean() > tolerance**2
    last = t[(t >= start) & (t < end) & outside]
    settled = start if last.empty else float(last.iloc[-1]) + 1 / SAMPLE_HZ
    return settled - start if settled <= end - 0.25 else None


def evaluate(case: Case, frame: pd.DataFrame) -> dict:
    t = frame.t_sec
    if len(frame) != round(case.duration_s * SAMPLE_HZ) or not np.allclose(
        t, np.arange(1, len(frame) + 1) / SAMPLE_HZ, rtol=0, atol=1e-8
    ):
        raise ValueError(f"{case.name}: incomplete or discontinuous 400 Hz timeline")
    if not np.isfinite(frame.to_numpy()).all():
        raise ValueError(f"{case.name}: invalid telemetry")
    metrics, when, failed = physical_metrics(frame)
    fault_time = when[failed[0]] if failed else None
    # Static equilibrium is measured from the gravity line through the COM.
    # Retain the uncorrected body angle and the same two-second RMS window.
    tail_pitch = frame.plant_pitch_deg[t >= t.iloc[-1] - 2]
    metrics["tail_pitch_std_deg"] = float(tail_pitch.std(ddof=0))
    metrics["tail_com_rms_deg"] = float((tail_pitch + case.com_deg).pow(2).mean() ** 0.5)
    if not case.brace_deg and case.mode != "actuator" and metrics["tail_com_rms_deg"] > 1:
        failed.append("pitch_unsettled")
    if metrics["tail_rms_velocity_mps"] > 0.02:
        failed.append("speed_unsettled")

    if case.force_n and fault_time is None:
        score_push(case, frame, metrics, failed)
    if case.brace_deg:
        score_recovery(case, frame, metrics, when, failed)
    elif case.speed:
        score_motion(case, frame, metrics, fault_time, failed)
    else:
        score_balance(case, frame, metrics, failed)
    if isinstance(case, VibrationCase):
        score_vibration(case, frame, metrics, failed)

    return {
        "case": asdict(case),
        "first_fault_s": fault_time,
        "metrics": metrics,
        "events_s": when,
        "failures": failed,
    }


def score_vibration(case, frame, metrics, failed):
    active = frame[(frame.t_sec >= 2) & (frame.t_sec < case.release_s)]
    hold = active[active.t_sec >= case.release_s - 3]
    metrics.update(
        hold_rate_rms_dps=float(hold.pitch_rate_dps.pow(2).mean() ** 0.5),
        hold_plant_rate_rms_dps=float(hold.plant_pitch_rate_dps.pow(2).mean() ** 0.5),
        active_peak_rate_dps=float(active.pitch_rate_dps.abs().max()),
        active_peak_com_deg=float((active.plant_pitch_deg + case.com_deg).abs().max()),
        active_slew_fraction=float(((active.actuator_saturation_flags.astype(int) & 3) != 0).mean()),
    )
    # Lagged electrical translation guardrails, applied during the stimulus.
    if metrics["active_peak_rate_dps"] >= 80:
        failed.append("pitch_rate")
    if metrics["active_peak_com_deg"] >= 10:
        failed.append("com_excursion")
    if metrics["active_slew_fraction"] >= 0.20:
        failed.append("slew_duty")


def physical_metrics(frame):
    summary = summarize_frame(frame)
    v = frame.plant_velocity_mps
    pitch = frame.plant_pitch_deg.abs()
    slips = frame[
        ["stepper_accumulated_cycle_slips_left", "stepper_accumulated_cycle_slips_right"]
    ].max(axis=1)
    # Compare emitted steps with plant travel over the same 100 ms. A
    # discrepancy during rapid pitch motion alone does not establish slip.
    step_speed = frame.emitted_step_velocity_sps * METERS_PER_STEP
    speed_gap = (step_speed - v).rolling(SAMPLE_HZ // 10).mean().abs()
    events = {
        "planner_acceleration": frame.planner_acceleration_limited > 0,
        "planner_jerk": frame.planner_jerk_limited > 0,
        "integral_limit": frame.velocity_integral_limited > 0,
        "anti_windup": frame.velocity_anti_windup_active > 0,
        "step_speed_gap": speed_gap > 0.15,
        "pitch_limit": frame.outer_pitch_target_limited > 0,
        "motor_limit": frame.command_saturated > 0,
        "slew_limit": (frame.actuator_saturation_flags.astype(int) & 3) != 0,
        "voltage_limit": (
            frame.stepper_voltage_saturated_left + frame.stepper_voltage_saturated_right
        )
        > 0,
        "traction_limit": frame.stepper_traction_saturated > 0,
        # Integrated at physics substeps, including slip between telemetry samples.
        "wheel_slip": frame.stepper_accumulated_slip_distance_m > 1e-6,
        "cycle_slip": slips > 0,
        "controller_fault": frame.controller_fault_flags != 0,
        "actuator_fault": frame.actuator_fault != 0,
        "fall": pitch > 75,
    }
    when = {key: first_time(frame, mask) for key, mask in events.items()}
    failed = [
        key
        for key in ("cycle_slip", "wheel_slip", "controller_fault", "actuator_fault", "fall")
        if when[key] is not None
    ]
    failed.sort(key=when.get)
    metrics = {
        key: summary[key]
        for key in (
            "max_abs_pitch_deg",
            "peak_velocity_mps",
            "tail_rms_pitch_deg",
            "tail_rms_velocity_mps",
            "tail_rms_pitch_rate_dps",
        )
    }
    metrics.update(
        peak_step_speed_gap_mps=float(speed_gap.max()),
        phase_peak_steps=float(frame.phase_error_steps.abs().max()),
        traction_peak=float(frame.stepper_traction_utilization.max()),
        slip_distance_m=float(frame.stepper_accumulated_slip_distance_m.max()),
        peak_slewed_sps=float(frame[["left_slewed_sps", "right_slewed_sps"]].abs().max().max()),
        peak_reference_acceleration_mps2=float(frame.reference_acceleration_mps2.abs().max()),
        peak_reference_jerk_mps3=float(frame.reference_jerk_mps3.abs().max()),
        peak_pitch_request_deg=float(frame.final_pitch_target_deg.abs().max()),
        peak_integral_mps2=float(frame.velocity_i_acceleration_mps2.abs().max()),
        cycle_slips_per_motor_max=int(slips.max()),
        slew_fraction=summary["actuator_stages"]["slew_limited_fraction"],
        travel_span_m=float(frame.plant_position_m.max() - frame.plant_position_m.min()),
    )
    for name in (
        "planner_acceleration",
        "planner_jerk",
        "pitch_limit",
        "integral_limit",
        "anti_windup",
        "motor_limit",
        "voltage_limit",
        "traction_limit",
    ):
        metrics[f"{name}_fraction"] = float(events[name].mean())
    return metrics, when, failed


def score_push(case, frame, metrics, failed):
    t, v = frame.t_sec, frame.plant_velocity_mps
    before = (t >= case.push_s - 1) & (t < case.push_s)
    target = float(v[before].mean()) if case.speed else 0.0
    metrics["push_recovery_s"] = settling_time(
        t,
        v,
        case.push_s,
        case.release_s if case.speed else case.duration_s,
        target,
        0.05 if case.speed else 0.02,
    )
    if metrics["push_recovery_s"] is None:
        failed.append("push_recovery")


def score_balance(case, frame, metrics, failed):
    t, v = frame.t_sec, frame.plant_velocity_mps
    metrics["drift_mps"] = float(v[t >= case.duration_s - 5].mean())
    metrics["rate_25_30hz_rms_dps"] = band_rms_equivalent(
        frame[t >= case.duration_s - 10], "plant_pitch_rate_dps", 25, 30
    )["rms"]
    if abs(metrics["drift_mps"]) > 0.005:
        failed.append("drift")


def score_motion(case, frame, metrics, fault_time, failed):
    # A stalled or fallen robot can look like an exceptionally good stop.
    if fault_time is not None and fault_time < case.release_s:
        return
    t, v = frame.t_sec, frame.plant_velocity_mps
    full_speed = case.mode != "actuator" and abs(case.speed) == TARGET_MPS
    tolerance = 0.03 if full_speed else (0.2 if abs(case.speed) < 0.1 else 0.1)
    hold = (t >= case.release_s - 3) & (t < case.release_s)
    target = -case.speed if case.mode == "reverse" else case.speed
    speed = float(v[hold].mean())
    if case.mode != "actuator":
        metrics["hold_feedback_mps"] = float(frame.velocity_feedback_estimate_mps[hold].mean())
        if not np.allclose(frame.user_velocity_mps[hold], target, atol=1e-6) and fault_time is None:
            raise ValueError(f"{case.name}: requested velocity was not applied")
    metrics.update(hold_mps=speed, tracking=speed / target, hold_std_mps=float(v[hold].std(ddof=0)))
    if metrics["hold_std_mps"] > 0.06:
        failed.append("hold_variation")
    if abs(speed / target - 1) > tolerance:
        failed.append("tracking")
    if case.mode == "reverse":
        first_leg = (t >= 6) & (t < 9)
        if fault_time is None and not np.allclose(
            frame.user_velocity_mps[first_leg], case.speed, atol=1e-6
        ):
            raise ValueError(f"{case.name}: initial velocity was not applied")
        initial = float(v[first_leg].mean())
        metrics["initial_hold_mps"] = initial
        metrics["initial_hold_std_mps"] = float(v[first_leg].std(ddof=0))
        if metrics["initial_hold_std_mps"] > 0.05:
            failed.append("initial_hold_variation")
        if abs(initial / case.speed - 1) > tolerance:
            failed.append("initial_tracking")
        crossed = first_time(frame, (t >= 9) & (t < case.release_s) & (v * target > 0))
        metrics["reversal_s"] = None if crossed is None else crossed - 9
    if fault_time is None:
        pos = frame.plant_position_m
        metrics["stop_excursion_m"] = float(
            (pos[t >= case.release_s] - pos[t < case.release_s].iloc[-1]).abs().max()
        )
        metrics["rebound_mps"] = max(0.0, float((-np.sign(target) * v[t >= case.release_s]).max()))
        metrics["stop_s"] = settling_time(t, v, case.release_s, case.duration_s)
        if metrics["stop_s"] is None:
            failed.append("stop")
        if full_speed:
            # Check every 250 ms window ending at or after the braking deadline.
            # The more vibration-sensitive 100 ms settling time stays in the report.
            rms = v.pow(2).rolling(SAMPLE_HZ // 4).mean().pow(0.5)
            metrics["post_brake_peak_rms_mps"] = float(rms[t >= case.release_s + 4].max())
            if metrics["post_brake_peak_rms_mps"] > 0.03:
                failed.append("slow_stop")
            if metrics["stop_excursion_m"] >= 1.25:
                failed.append("braking_distance")
        if case.mode != "actuator" and metrics["rebound_mps"] >= 0.15:
            failed.append("rebound")


def score_recovery(case, frame, metrics, when, failed):
    t, v = frame.t_sec, frame.plant_velocity_mps
    # A controller run-up starts at rest after the command. An imposed
    # fixture is already moving at the command. Measure both at reversal.
    metrics["entry_mps"] = float(v[t < 10].iloc[-1])
    catch = first_time(frame, (t >= 10) & (frame.u_sps * case.brace_deg > 0))
    when["catch_command"] = catch
    metrics["launch_mps"] = None if catch is None else float(v[t < catch].iloc[-1])
    controller_runup = case.mode != "direct_brace" and not case.runup_sps
    if controller_runup:
        if (
            catch is None
            or metrics["launch_mps"] * case.brace_deg >= 0
            or not (frame.u_sps[(t >= 10) & (t < catch)] * case.brace_deg < 0).any()
        ):
            failed.append("no_runup")
    upright = first_time(frame, (t >= 10) & (frame.plant_pitch_deg * case.brace_deg <= 0))
    metrics["upright_s"] = None if upright is None else upright - 10
    recovery = analyze_recovery(frame, equilibrium_deg=-case.com_deg)["events"]
    for key in ("brace_release", "brace_recontact", "stable_recovery"):
        when[key] = recovery[key]["time_s"] if recovery[key] else None
    stable = when["stable_recovery"]
    metrics["stable_s"] = None if stable is None else stable - 10
    if (
        not frame.brace_contact_active[t < 10].iloc[-1]
        or when["brace_release"] is None
        or upright is None
    ):
        failed.append("no_capture")
    if when["brace_recontact"] is not None:
        failed.append("recontact")
    if (
        when["stable_recovery"] is None
        or metrics["tail_rms_pitch_rate_dps"] >= 15
        or metrics["tail_com_rms_deg"] >= 0.5
    ):
        failed.append("brace_unsettled")

    if controller_runup:
        if upright is not None and metrics["upright_s"] >= 1:
            failed.append("slow_capture")
        if metrics["travel_span_m"] >= 1:
            failed.append("recovery_travel")


def check_symmetry(results):
    for name, result in results.items():
        case = result["case"]
        if not name.endswith("_pos") or not case["speed"]:
            continue
        other = results[name.removesuffix("_pos") + "_neg"]
        if "tracking" not in result["metrics"] or "tracking" not in other["metrics"]:
            continue
        difference = abs(result["metrics"]["tracking"] - other["metrics"]["tracking"])
        for member in (result, other):
            member["metrics"]["asymmetry"] = difference
            if difference > 0.1 and "asymmetry" not in member["failures"]:
                member["failures"].append("asymmetry")


def compare(results, baseline):
    if results.keys() != baseline.keys():
        raise ValueError("Benchmark case sets differ")
    for name, result in results.items():
        previous = baseline[name]
        if result["case"] != previous["case"]:
            raise ValueError(f"{name}: baseline scenario differs")
        if "timeline_sha256" in previous:
            result["identical_timeline"] = result["timeline_sha256"] == previous["timeline_sha256"]
        result["delta"] = {
            key: value - previous["metrics"][key]
            for key, value in result["metrics"].items()
            if value is not None and previous["metrics"].get(key) is not None
        }
        result["new_failures"] = sorted(set(result["failures"]) - set(previous["failures"]))
        result["resolved"] = sorted(set(previous["failures"]) - set(result["failures"]))


def report(results, baseline):
    passed = sum(not r["failures"] for r in results.values())
    lines = [
        "# StepperPhaseElectrical benchmark",
        "",
        f"**{passed} of {len(results)} cases passed.** Speeds are physical plant means.",
        "Body and COM show final 2 s RMS angles. Stop time uses 100 ms RMS speed. "
        "The 4 s braking check uses 250 ms RMS speed.",
        "",
        "| Case | Result | Hold m/s | Tracking | Stop m | Body RMS ° | COM RMS ° | Phase steps (peak) |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    if any(r["case"]["mode"] == "actuator" for r in results.values()):
        lines.insert(4, "Actuator rows lock pitch. Only brace_32000 rows use an imposed run-up.")
    if baseline:
        matched = sum(r.get("identical_timeline", False) for r in results.values())
        if all("identical_timeline" in r for r in results.values()):
            lines.insert(
                4, f"{matched} of {len(results)} timelines match the baseline byte for byte."
            )
        lines.insert(
            4,
            "Parentheses show changes from the baseline. Tracking changes are in percentage points.",
        )
    for name, result in results.items():
        metrics = result["metrics"]
        status = ", ".join(result["failures"]) or "PASS"
        if result["first_fault_s"] is not None:
            status += f" (first at {result['first_fault_s']:.4f} s)"
        if result.get("new_failures"):
            status = "**Regression** " + status
        cells = [f"[{name}]({name}/timeline.csv)", status]
        for key in (
            "hold_mps",
            "tracking",
            "stop_excursion_m",
            "tail_rms_pitch_deg",
            "tail_com_rms_deg",
            "phase_peak_steps",
        ):
            value = metrics.get(key)
            if value is None:
                cells.append("—")
                continue
            cell = f"{value:.1%}" if key == "tracking" else f"{value:.3f}"
            delta = result.get("delta", {}).get(key)
            if delta is not None:
                cell += f" ({100 * delta:+.1f})" if key == "tracking" else f" ({delta:+.3f})"
            cells.append(cell)
        lines.append("| " + " | ".join(cells) + " |")
    lines.extend(
        [
            "",
            "## Recovery and braking",
            "",
            "| Case | Push recovery s | Reversal s | Stop s | Peak RMS after 4 s (m/s) | Rebound m/s | Run-up m/s | Upright s | Stable s | Travel span m |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for name, result in results.items():
        metrics = result["metrics"]
        if not (
            result["case"]["force_n"] or result["case"]["brace_deg"] or result["case"]["speed"]
        ):
            continue
        cells = [name]
        for key in (
            "push_recovery_s",
            "reversal_s",
            "stop_s",
            "post_brake_peak_rms_mps",
            "rebound_mps",
            "launch_mps",
            "upright_s",
            "stable_s",
            "travel_span_m",
        ):
            cells.append("—" if metrics.get(key) is None else f"{metrics[key]:.3f}")
        lines.append("| " + " | ".join(cells) + " |")
    lines.extend(
        [
            "",
            "## Authority and physical limits",
            "",
            "Percentages are fractions of the entire run at each limit. Grip is peak sampled demand "
            "as a fraction of available traction. Slip integrates wheel travel relative to the ground.",
            "",
            "| Case | Hold SD m/s | Peak jerk m/s³ | Planner accel | Pitch | Slew | Voltage | Peak SPS | Grip | Slip mm |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for name, result in results.items():
        m = result["metrics"]
        std = f"{m['hold_std_mps']:.3f}" if "hold_std_mps" in m else "—"
        lines.append(
            f"| {name} | {std} | {m['peak_reference_jerk_mps3']:.2f} | "
            f"{m['planner_acceleration_fraction']:.1%} | {m['pitch_limit_fraction']:.1%} | "
            f"{m['slew_fraction']:.1%} | {m['voltage_limit_fraction']:.1%} | "
            f"{m['peak_slewed_sps']:.0f} | {m['traction_peak']:.2f} | {1000*m['slip_distance_m']:.3f} |"
        )
    if any("gyro_hz" in result["case"] for result in results.values()):
        lines.extend([
            "",
            "## Isolated pitch gyro tones",
            "",
            "Peak and slew duty cover 2 s to release. RMS covers the last 3 s before release.",
            "",
            "| Case | Input RMS °/s | Estimated RMS °/s | Plant RMS °/s | Peak estimated °/s | Peak COM ° | Slew duty |",
            "|---|---:|---:|---:|---:|---:|---:|",
        ])
        for name, result in results.items():
            m = result["metrics"]
            lines.append(
                f"| {name} | {result['case']['gyro_rms_dps']:g} | {m['hold_rate_rms_dps']:.2f} | "
                f"{m['hold_plant_rate_rms_dps']:.2f} | {m['active_peak_rate_dps']:.2f} | "
                f"{m['active_peak_com_deg']:.2f} | {m['active_slew_fraction']:.1%} |"
            )
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/balancer_benchmark")
    parser.add_argument("--pid", type=Path, default=ROOT / "pid.conf")
    parser.add_argument("--suite", choices=SUITES, default="target")
    parser.add_argument("--output", required=True, type=Path, help="New run directory")
    parser.add_argument("--baseline", type=Path, help="Earlier run directory")
    parser.add_argument(
        "--exact", action="store_true", help="Require identical timelines to --baseline"
    )
    parser.add_argument("--strict", action="store_true", help="Fail for any unmet target")
    args = parser.parse_args()
    if args.exact and not args.baseline:
        parser.error("--exact requires --baseline")
    if not args.binary.is_file():
        parser.error("Build the host target with cmake --build build --target balancer_benchmark")
    if args.output.exists():
        parser.error("Choose a new output directory to preserve previous runs")
    previous = None
    if args.baseline:
        previous = json.loads((args.baseline / "summary.json").read_text())["results"]
    out = args.output
    out.mkdir(parents=True)
    metadata = {
        "profile": "StepperPhaseElectrical",
        "suite": args.suite,
        "sample_hz": SAMPLE_HZ,
        "binary": str(args.binary.resolve()),
        "pid_profile": str(args.pid.resolve()),
        "binary_sha256": hashlib.sha256(args.binary.read_bytes()).hexdigest(),
        "pid_sha256": hashlib.sha256(args.pid.read_bytes()).hexdigest(),
        "baseline": str(args.baseline.resolve()) if args.baseline else None,
        "source": "tools/benchmark_simulator.py and tests/simulator/simulator_benchmark_main.cpp",
        "transformation": "Full rate simulator rows. Hold means over final 3 s before release, tail RMS over final 2 s.",
    }
    write_metadata_json(out / "metadata.json", metadata)
    results = {}
    for case in cases(args.suite):
        directory = out / case.name
        frame = case.run(args.binary.resolve(), args.pid, directory)
        write_metadata_json(directory / "metadata.json", {**metadata, "scenario": asdict(case)})
        result = evaluate(case, frame)
        result["timeline_sha256"] = hashlib.sha256(
            (directory / "timeline.csv").read_bytes()
        ).hexdigest()
        results[case.name] = result
    check_symmetry(results)
    if previous is not None:
        compare(results, previous)
    write_summary_json(out / "summary.json", {**metadata, "results": results})
    table = report(results, args.baseline)
    (out / "report.md").write_text(table)
    print(table)
    print(f"Report in {out / 'report.md'}")
    if args.exact and not all(r.get("identical_timeline") for r in results.values()):
        return 1
    return int(
        any(r["failures"] if args.strict else r.get("new_failures") for r in results.values())
    )


if __name__ == "__main__":
    raise SystemExit(main())
