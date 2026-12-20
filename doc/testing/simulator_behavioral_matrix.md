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

## Expected failures

Two electrical cases remain strict expected failures on the root profile.

- The noisy 2 N push reaches the balance rail and fallover boundary.
- A ±0.05 rad physical COM offset leads to about 1.23 m of travel in 45 s
  with fixed trim set to zero. The smaller ±0.004 rad case must pass in
  both directions over 60 s.

An unexpected pass fails the run so the corresponding marker can be reviewed.
The generated matrix reports the counts for the current run.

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
