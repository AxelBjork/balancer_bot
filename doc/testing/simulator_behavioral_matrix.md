# Simulator behavioral matrix

The maintained controller-level comparison is the Python suite in
[`tests/python/test_sim_scenarios.py`](../../tests/python/test_sim_scenarios.py).
Every shared behavior runs against two explicit configurations:

| Model | Physics profile | PID file |
| --- | --- | --- |
| `DirectActuator` | `direct_actuator` | `tests/data/direct_actuator_pid.conf` |
| `StepperPhaseElectrical` | `stepper_phase_electrical` | `pid.conf` |

The physics profiles, geometry, estimator, scenario definitions, and assertions
are fixed comparison inputs. Tuning changes controller weights only. The
common plant equations and controller law are documented in
[`doc/arch/control_plant.md`](../arch/control_plant.md); the electrical
actuator realization is documented in the
[`StepperPhaseElectrical test profile`](stepper_phase_electrical.md).

## Scope

The matrix reports the individual runs of each composite scenario. It covers

- neutral balance, noise, disturbances, and long-horizon behavior
- signed `±1°`, `±2°`, `±4°`, and harder high-angle recovery
- drive, stop, reversal, initial velocity, and reduced-authority behavior
- attitude-authority and estimator/uncertainty cases
- motion and disturbances with fixed trim, plus signed ±0.004 rad COM
  offsets with zero trim on the electrical plant
- startup and fallover/re-arm boundaries.

Acceptance rejects falls, controller or actuator faults, non-finite state,
extreme persistent pitch/rate, sustained rail operation, and clear late-window
growth. Bounded oscillation remains distinguishable from divergence. Composite
diagnostics record each signed, disturbance, gain, or uncertainty sub-run in
the build tree.

## COM calibration

The electrical matrix requires both signs of ±0.004 rad to pass with zero
trim for 60 s. For ±0.05 rad, each run uses a temporary copy of the root
profile with equal and opposite fixed trim. Peak displacement must stay
within 5 cm over 45 s. The final 5 s must stay within 2 mm/s net drift
and 20 mm/s RMS plant speed. One-second net rates from completed wheel
steps must stay within 50 SPS and finish within 25 SPS on each wheel.
Instantaneous motor commands sampled at 10 Hz can alias vibration into
apparent wheel motion.

## Artifacts and interpretation

Run the matrix with:

```bash
pytest -q tests/python/test_sim_scenarios.py
```

The test harness writes:

- `build/sim/simulator_behavioral_matrix.json` — machine-readable scenario,
  model, status, config, and principal metrics;
- `build/sim/simulator_behavioral_matrix.md` — generated human-readable table;
- per-sub-run `behavioral_diagnostics.json` files under the model artifact
  directories.

The artifacts are simulator evidence only. They do not authorize a hardware
configuration. Preserve the PID file, repository revision, scenario metadata,
and physics profile whenever quoting a result.

## Isolated gyro vibration sweep

Run the diagnostic separately from the frozen acceptance suite. Choose a new
output directory for each run. Use `--baseline` with an earlier directory to
compare scenarios, or `--strict` to return a failure for any missed target.

```bash
python3 tools/benchmark_simulator.py --suite vibration --output build/sim/vibration
```

Each StepperPhaseElectrical run injects one sine into the pitch gyro at IMU
sample time, before quantization, chip filtering and the production estimator.
The peak amplitude is √2 times the specified RMS. The tone starts at 2 s and
ends at release after an integer number of cycles. Its amplitude and frequency
are independent of motion. The quiet control uses exactly the same scenarios.

The fixture pairs +3.7° physical COM offset with the recorded −3.7° fixed trim
in `pid.conf`. It uses the configured drive cap. Each input runs at rest, at
±0.4 and ±0.65 m/s, and through a ±0.4 m/s reversal in either direction.
Run each tone at half, nominal and double the reference RMS.

| Raw gyro band (Hz) | Tone (Hz) | Reference RMS (°/s) | Observed RMS A / B / C (°/s) |
|---|---:|---:|---:|
| 11–17 | 14 | 30 | 34.6 / 20.7 / 29.0 |
| 17–25 | 20 | 20 | 19.6 / 18.4 / 25.0 |
| 25–31 | 30 | 20 | 19.9 / 22.7 / 19.4 |
| 31–35 | 33 | 18 | 14.3 / 18.7 / 18.4 |
| 35–41 | 37 | 12 | 11.1 / 12.5 / 11.3 |
| 45–55 | 48 | 6 | 6.3 / 9.4 / 4.8 |

The source is `data/server/telemetry_20261221-222820_00.csv`, run 3544156831,
session 0. The windows use inclusive zero-based rows and controller time.

| Window | Rows | Seconds |
|---|---|---|
| A, reverse | 3600–4449 | 9.72749–11.84999 |
| B, forward | 7229–8308 | 18.80249–21.50000 |
| C, forward | 14989–15588 | 38.20249–39.69999 |

For each window, verify consecutive packets and 2–3 ms sample intervals,
then linearly resample `gyro_pitch_rate_dps` at 400 Hz from the first timestamp
up to the last timestamp (exclusive). Apply the shared Hann-windowed
`band_rms_equivalent` to each band. Reference levels approximate the median
of the three windows. The capture is only needed to revisit those choices.

The report compares estimated and true plant rate RMS over the final three
seconds before release. During injection the diagnostic flags a peak estimated
rate ≥80°/s, peak pitch relative to COM equilibrium ≥10°, or motor slew limiting
on ≥20% of ticks. The normal fault, slip, tracking, symmetry and settling
checks still apply. Use the results to compare disturbance tolerance. A
single tone concentrates an entire band's energy, and closed-loop hardware
motion can contribute to that energy. These cases cannot establish a physical
source or a phase margin. The slower 4–10 Hz swings and isolated impacts are
excluded from the input profiles.

## What is deliberately separate

The behavioral matrix is not the entire simulator test surface. Dedicated C++
tests cover:

- StepperPhaseElectrical current dynamics, phase geometry, power consistency,
  fixed-field ringdown, and numerical convergence;
- STEP scheduling and timestamp/event behavior;
- direct-versus-UDP transport and artifact serialization;
- the legacy seven-case transfer catalog and actuator-stress profiles;
- estimator, input, safety, and message-schema invariants.

These are separate because they answer different questions; adding a
DirectActuator twin to every physics or transport test would obscure rather
than improve the comparison.
