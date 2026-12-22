# Testing Strategy

The project uses four complementary test layers:

- C++ unit and integration tests
- Python SIL tests against the production UDP boundary
- deterministic transfer-validation tests
- host/AFL fuzz-harness validation

## Validation vocabulary

These terms refer to different layers of the same validation workflow:

- **Behavioral matrix** — the shared controller-level acceptance slice in
  `tests/python/test_sim_scenarios.py`. Each scenario is parameterized over both `DirectActuator`
  and `StepperPhaseElectrical` with explicit PID files. This is the maintained source of truth for
  cross-model controller behavior; the DirectActuator scope remains in the same Python suite.
- **DirectActuator** — the current-force reference profile retained alongside
  `StepperPhaseElectrical` for cross-model behavioral comparison.
- **Transfer matrix** — the legacy seven-case catalog used by the simulator CLI, UDP artifact
  workflow, tuner, and fuzz harnesses: four nominal cases plus three actuator-stress cases. It is
  retained for those interfaces and is not cross-model controller acceptance evidence.
- **Acceptance function** — the shared pass/fail decision applied to one completed scenario. It
  checks hard failures such as falls, faults, non-finite values, excessive pitch, tail RMS, and
  continuous saturation.
- **Behavioral-matrix validation** — running each shared controller behavior against both plants
  and preserving a result row for every execution. Strict model-specific xfails remain visible and
  are not counted as shared success. The generated Python artifact also records concrete sub-runs
  from scenarios that sweep signs, disturbances, or uncertainty.
- **Transfer-matrix validation** — running the legacy deterministic simulator matrix and
  preserving the per-run evidence and manifest. This is a software-model gate, not authorization
  to run candidate gains on hardware.
- **Direct-versus-UDP equivalence** — a separate focused protocol check. The current Python test
  compares the direct engine and simulator UDP wrapper tick-for-tick for transfer catalog index `1`;
  it is not an all-seven-case equivalence proof. The test’s inline scenario comment currently names a
  different case than the catalog order, so use the numeric index until that source comment is
  corrected.

When other pages say “transfer matrix” or “acceptance catalog,” they mean the legacy seven-case
workflow unless they explicitly describe the behavioral matrix. The [simulator behavioral matrix]
(simulator_behavioral_matrix.md) is the Python cross-model controller-behavior gate. The
[StepperPhaseElectrical test profile](stepper_phase_electrical.md) explains actuator/profile limits; the
[current status](../status.md) reports confidence rather than redefining either gate.

## Electrical performance benchmark

Use the deterministic host benchmark to evaluate a controller change or check a simulator
refactor. Each run uses `StepperPhaseElectrical`, the production MotorRunner and timestamped
STEP events. It needs no hardware or UDP service. The normal host build includes the runner.
The 50-case `acceptance` suite runs as part of `pytest --build` with the offline authority
profile. To keep the full timelines and a comparison report, run it from the repository root
after configuring CMake.

```sh
cmake --build build --target balancer_benchmark
python3 tools/benchmark_simulator.py --suite acceptance --strict \
  --pid tests/data/stepper_authority_pid.conf --output build/benchmark/run-01
```

All 50 cases use controller commands throughout. They include two neutral runs, two
stationary pushes, 30 signed motion cases and 16 momentum recoveries. Motion includes
noisy full-speed holds in both directions. Recovery covers ±64–69° with a four-second
stick hold, plus a short hold and a noisy start at ±67°. The controller builds its
own momentum before reversing. Direct stationary catches, externally imposed moving
starts and pitch-locked motor tests are separate diagnostics.

### Frozen controller reference

[Acceptance v1](../../tests/data/stepper_acceptance_v1/summary.json) records the inputs,
profile checksum, selected metrics and timeline hashes from the 50 passing cases before
the controller cleanup. Pytest checks the scenarios and profile against this fixture
and runs the performance checks. For a behavior-preserving refactor, also run the
following exact comparison with a matching Release build on Linux x86-64 with GCC 16.1.
The frozen summary labels the compiler as GCC 11.4 in error. The original binary matches
the recorded SHA-256 and its ELF `.comment` section identifies GCC 16.1.0.

```sh
python3 tools/benchmark_simulator.py --suite acceptance --strict --exact \
  --pid tests/data/stepper_authority_pid.conf --baseline tests/data/stepper_acceptance_v1 \
  --output build/benchmark/controller-check
```

Exact hashes are sensitive to toolchain and floating-point differences. For a deliberate
controller change, omit `--exact` and inspect the metric deltas alongside the pass criteria.
Keep v1 intact when creating a new baseline. Raw timelines stay under `build/`.

### Diagnostic runs

Use these commands for the smaller comparison matrix and physical stress tests.

```sh
python3 tools/benchmark_simulator.py --output build/benchmark/before
python3 tools/benchmark_simulator.py --pid tests/data/stepper_authority_pid.conf \
  --output build/benchmark/after --baseline build/benchmark/before
python3 tools/benchmark_simulator.py --suite limits --output build/benchmark/grip
python3 tools/benchmark_simulator.py --suite recovery --pid tests/data/stepper_authority_pid.conf \
  --output build/benchmark/recovery
```

Each output directory must be new. Start with `report.md`, then use `summary.json` for the
metrics, first event times, failures and numeric changes. Each case retains a full 400 Hz
`timeline.csv` with its input metadata. The case comes from
[`tools/benchmark_simulator.py`](../../tools/benchmark_simulator.py) and the simulator-only
fixtures live in [the host runner](../../tests/simulator/simulator_benchmark_main.cpp).
Use `--pid FILE` for another validated profile or `--binary PATH` for another build.

- A standalone run reports all unmet goals and returns success if it completed. Use
  `--strict` to return a failure for any missed target.
- With `--baseline DIR`, a new failure reason on any case returns a failure. The comparison
  requires matching scenarios. Numeric changes within a threshold remain visible.
- Add `--exact` to a baseline comparison to require identical CSVs, including sample order,
  at the writer's 12 significant digits. Use the same compiler, build settings and inputs.
  The report records hashes for the binary, PID and each timeline.

### Reading the scenarios

The `acceptance`, `recovery` and default `target` suites use a fixed 1.5 m/s joystick range.
The table describes `target`, which retains the original named fixtures for comparisons.
Only the offline process raises this range after validating the PID file. It
requires room for the nominal field speed and full turn allocation. The shipped
`pid.conf` still requests 0.3 m/s and production validation still reserves
75% of the field budget after turn allocation. Neither file alone enables
the benchmark range on hardware.

| Cases | Experiment |
|---|---|
| Neutral and push | 30 s at rest with ideal or seeded noisy sensors. The noise case uses seed 42, 0.20 m/s² accelerometer and 0.015 rad/s gyro standard deviations. Separate signed 0.5 N pulses last 100 ms. |
| Drive | Request both signs from 0.05 through 1.5 m/s at 2 s. Release at 14 s and observe through 25 s. A ramp pair takes 2 s to reach 0.5 m/s. Reversals at 0.3 and 1.5 m/s change direction at 9 s and release at 17 s. Reduced grip repeats 1.5 m/s at a traction coefficient of 0.5. |
| Bias and moving push | Hold the same physical COM offset for both signs, then repeat with opposite bias. Moving pushes oppose the 1.5 m/s request at 11.5 s. |
| Actuator | Lock pitch mechanically, inhibit control and ramp the field at 0.25 m/s² through MotorRunner. Compare plant travel with emitted steps. Controller outputs in these traces are inactive. |
| Brace | Start at ±67°. A signed 0.06 joystick request begins at 10 s and ends at 14 s. In `brace_0` the controller builds momentum from rest. In `brace_32000` an external fixture ramps opposite the lean from 9.5 s to supply a moving initial condition for the direct catch. |

The `limits` suite locks pitch and requests ±1.5 m/s with field ramps of 1, 4 and
8 m/s² or a step through MotorRunner. It repeats these at traction coefficients
of 1.0 and 0.5. Failures here locate boundaries. The `envelope` suite retains
the original 44 scenarios through 2 m/s with per-request drive ranges, a
held brace command and the original direct catch. Generate a fresh baseline within each suite when the
scenario definitions or CSV columns change.

The [recovery suite](#momentum-recovery-experiment) exercises the controller's
run-up in both directions. The brace supplies pitch torque only, without
sliding resistance or wheel unloading. Hardware and the UDP simulator retain
the existing direct catch.

### Authority audit

| Layer | Interpretation |
|---|---|
| Geometry | At 6,400 microsteps per revolution and 41.2 mm radius, 1.5 m/s requires about 37,085 SPS. With 48,000 common SPS and 1,600 turn SPS, this leaves about 9,315 SPS before the configured rail at full turn. The 64,000 SPS scheduler ceiling says nothing about phase coherence. |
| Reference | The [offline profile](../../tests/data/stepper_authority_pid.conf) raises acceleration and braking from 0.25 to 1 and 1.5 m/s² respectively, and jerk from 1 to 4 m/s³. These shape the driver request. The inner balance correction bypasses the planner. |
| Velocity feedback | A proportional loop needs sustained speed error to request steady lean under load. The profile uses the existing bounded integral with gain 6 s⁻², leak time 10 s and limit 2 m/s², and a 1 Hz feedback pole. It leaves the inner gains and IMU filters alone. |
| Pitch | The motion budget rises from 10° to 15° (1.73 to 2.63 m/s² equivalent). It covers reference plus feedback. The separate total setpoint, fallover, fault and rearm checks remain in place. |
| Motor and contact | 200,000 SPS/s corresponds to 8.09 m/s² of field acceleration before taper, burst or braking allowances. Grip depends on the solved tire forces. Check wheel slip separately from electrical cycle slips and [motor voltage limits](stepper_phase_electrical.md). |

The first comparison with the discrete planner gave the following results in
both directions. The table uses the `target` suite above with the same planner
and plant for both profiles. Values are magnitudes.

| Metric | `pid.conf` | Offline authority profile |
|---|---:|---:|
| Hold at 0.05 m/s | 0.016 m/s | 0.046 m/s |
| Hold at 1.5 m/s | 1.357 m/s | 1.482 m/s |
| Maximum travel after release at 1.5 m/s | 4.107 m | 1.118 m |
| Peak reverse speed after release | 0.023 m/s | 0.088 m/s |
| Full reversal to first crossing of zero speed | 5.878 s | 1.138 s |
| Stable recovery after moving brace handoff | 4.35 s | 8.84 s |

Before adding the momentum maneuver, the offline profile passed 30 of 38 cases. Six COM-offset cases exceeded
the 1° body pitch criterion even though the offset-adjusted COM angle was
within 0.51° RMS in those cases. Both stationary brace starts failed.
The current benchmark measures settling about the physical COM equilibrium.
It still reports both angles. With momentum enabled, all 38 target cases
pass under these criteria. Keep the profile experimental. Its higher braking
rebound and slower recovery settling matter even when the final state passes.

Raising the offline motion limit alone from 15° to 20° left the clean 1.5 m/s
hold and stop unchanged. At ±67° the controller run-up settled in 8.30 s
instead of 9.90 s, while the imposed moving handoff took 9.82 s instead of
8.84 s. Keep the 15° baseline for comparisons. The hardware profile remains at 10°.

In the locked-pitch `limits` suite the 4 m/s² ramp held at nominal grip.
At half grip the wheels slipped first and the motors then lost phase, even
without slew limiting. At nominal grip the 8 m/s² ramp and the step request
also slipped. A slew limit alone cannot establish no-slip contact in this
model. These are discrete test points, not calibrated hardware limits.

### COM trim comparison

Set `fixed_com_trim_deg` to the signed body pitch at which the COM is over
the axle. A +2° forward COM offset needs −2° of trim. Recheck the setting
after a change to the battery, weights or payload. Aim for less than 0.5°
of residual error. Leave IMU orientation and adaptive trim unchanged.

The electrical tests cover ±0.004 rad without trim, ±0.05 rad with matching
trim, and ±2.5° of trim with both signs of 0.5° residual error. At the error
boundary the root profile allows 15 cm of travel in 60 s and 2 mm/s of mean
drift over the final 5 s. Signed translation is also checked with ±3° of
trim and 15 ms of added IMU delay. Recovery settling uses lean relative to
equilibrium. The physical brace angle and travel limit still apply.

The comparison below predates removal of the adaptive learner. It integrated
residual speed at neutral. Its trust flag indicated convergence of a filtered
angle without establishing the actual COM offset.

These are travel spans (maximum minus minimum plant position) over 60 s of neutral
`StepperPhaseElectrical` simulation, starting upright with clean sensors. Each row
repeats with the opposite offset and gives the same rounded span for both signs.
The historical adaptive run used gain 4 and a 4° limit.
The fixed run uses the negative of the exact fixture offset with learning disabled.

| Profile | Absolute offset | Off | Adaptive | Known fixed trim |
|---|---:|---:|---:|---:|
| `pid.conf` | 0.004 rad (0.229°) | 7.3 cm | 4.0 cm | 0.2 cm |
| `pid.conf` | 1.5° | 25.4 cm | 29.5 cm | 0.4 cm |
| `pid.conf` | 0.05 rad (2.865°) | 163.7 cm | 163.9 cm | 0.7 cm |
| Authority PI | 1.5° | 18.4 cm | 14.2 cm | 0.5 cm |

At 1.5° the learned correction reached only about 0.56° on either profile.
The fixed column is an ideal calibration reference. The simulator knows the imposed
offset and the controller has no equivalent ground truth on hardware.
`SimulatorRunnerTest.FixedTrimCompensatesKnownPhysicalBiasInBothDirections`
covers the signed fixed-trim case without changing the frozen acceptance suite.

The authority profile passed all 50 acceptance cases with learning on or off.
Removing the chassis-rotation correction in a separate run failed the negative
noisy drive's braking check and the positive noisy brace's settling check.

### Working targets

These are engineering comparison criteria. A passing tracking fraction can still fall short
of a desired physical speed. Read the achieved hold speed and stopping distance together.

- Use the mean signed **plant** velocity in the final 3 s before release, and 6–9 s for the
  first reversal leg. Allow 3% error for controlled 1.5 m/s holds on both legs,
  20% at 0.05 m/s and 10% elsewhere. A difference greater than 10 percentage
  points between signed tracking fractions fails the pair.
  Hold standard deviation above 0.05 m/s also fails to catch oscillations hidden by the mean.
- Measure maximum position excursion from the last sample before release. Stop time uses
  trailing 100 ms RMS speed below 0.02 m/s through the end, confirmed for at least 250 ms.
  Moving push recovery uses 0.05 m/s error relative to the preceding second's mean speed.
- Require less than 0.15 m/s rebound for controlled motion. From 1.5 m/s, require less
  than 1.25 m travel after release and at most 0.02 m/s RMS in every trailing 250 ms
  window ending 4 s or more after release. The shorter 100 ms stop metric remains
  sensitive to brief motion. With seeded noise it reached 5.81 s in one direction.
  Pytest also preserves the under-4 s check on the 100 ms metric for clean full-speed
  drives and reversals.
- Require final 2 s RMS speed at most 0.02 m/s and ordinary COM angle RMS at most 1°.
  The simulated gravity torque uses body pitch plus the prescribed physical COM offset.
  Use this sum for `tail_com_rms_deg`, leaving raw body RMS and `tail_pitch_std_deg`
  visible. This correction uses only the fixture offset during scoring.
  Neutral drift uses the last 5 s with a 0.005 m/s limit. The final 10 s provide the
  25–30 Hz plant pitch-rate RMS for vibration comparisons.
- Brace recovery requires contact before the command, release, upright crossing, stable recovery
  per [the shared analyzer](../../tools/analyze_recovery.py), no recontact and final COM angle
  and pitch rate RMS below 0.5° and 15°/s. A controller-generated recovery must move opposite
  the lean before reversing, cross upright in under 1 s and stay within a total travel span
  below 1 m. Upright and stable times include the run-up after the 10 s command. Run-up speed is measured immediately before
  the first command into the lean. Entry speed is recorded separately in the JSON.
- A cycle slip on either motor, accumulated wheel slip over 1 µm, controller or actuator fault, or pitch beyond 75° fails the
  case. Invalid post-failure holds and stops are omitted. Limit events and a 100 ms mean
  emitted-step versus chassis speed gap above 0.15 m/s are diagnostic. Body rotation also
  contributes to this gap. Truncated, non-finite or discontinuous timelines invalidate a run.

## Component Coverage

| Component | Unit tests | Simulator | Hardware |
| --- | --- | --- | --- |
| IMU | Axis mapping, circular fusion, wrap, reliability, and timing | Production sampling path with noise, bias, loss, and lag | Restrained orientation, axle rotations, and upright return |
| Motor feedback | Pulse scheduling, completed steps, reversal, saturation, and faults | Quantized completed-step feedback through actuator/tire dynamics | Restrained direction, step polarity, and missed-step checks |
| Balance control | Equation signs, cadence, limits, reset, and fixed COM trim | Release and symmetric-push recovery across nominal and corner plants | Thirty-second neutral balance and restrained fallover |
| Joystick/velocity control | Ramp, reversal, command symmetry, and stopping | Cross-model drive/stop/reversal and signed COM-offset scenarios | Equal positive/negative command response and stopping |
| Plant physics | Nonlinear/linear small-angle signs and parameter influence | Nonlinear cart-pole, actuator lag, traction, tire, and measured geometry | Parameters come from measured hardware; mismatches become simulator defects |
| Safety | Fallover, stale IMU, saturation, and actuator-fault paths | Fault-free finite state, pitch margin, and saturation-duration gates | Restrained fallover followed by cautious unrestrained validation |
| Runtime/telemetry | Message bus, timestamps, schema, and artifact parsing | Production UDP message path plus focused direct/simulator timeline equivalence | Telemetry-server capture used for transfer diagnosis |

## C++ Test Layer

`balancer_tests` covers the low-level behavior that is easiest to verify in-process:

- `motor_runner_test.cpp`
  time-based motor slew, pulse-frame scheduling, completed-step accumulation, reversal, and faults
- `control_loop_test.cpp`
  v12 planner/outer-loop equations, signs, cadence, saturation, reset paths, and completed-pulse feedback
- `simulator_runner_test.cpp`
  sign conventions, engine equivalence, all seven transfer scenarios, plant/IMU parameter A/B
  coverage, and physical invariants
- `time_service_test.cpp`
  exact tick publication and runtime monotonicity
- `latency_test.cpp`
  stepper timing/path sanity

Run it with:

```bash
./build/balancer_tests
```

## Executable and build boundaries

The main host workflow and the additional validation tools are different entry points:

| Target or layer | How it is built or run | What it proves |
| --- | --- | --- |
| `balancer_tests` | Built by `pytest --build`; run through CTest or directly | In-process controller, service, timing, simulator, and transfer-matrix checks |
| `balancer_simulator` and `balancer_simulator_tuner` | Built by `pytest --build`; tuner is a dependency of the simulator target | Deterministic scenario service, direct summaries, artifacts, and candidate evaluation |
| `sil_app` | Built by `pytest --build`; exercised by Python SIL tests | Production service/message-bus/UDP path without a plant or hardware backend |
| `balancer_plant_audit` | Build separately with `cmake --build build --target balancer_plant_audit` | Linearized plant and model consistency checks |
| AFL++ harnesses | `pytest --fuzz --build-only` or compiler-independent fuzz smoke | Fuzz target execution and corpus coverage, not transfer acceptance |
| `balancer_pi` | Raspberry Pi cross-build through `build_cmake OFF` | Physical deployment artifact; host validation does not prove hardware behavior |

The repository-root [`conftest.py`](../../conftest.py) owns the `pytest --build` options and build
workflow. [`tests/python/conftest.py`](../../tests/python/conftest.py) owns process fixtures and
binary discovery for the Python tests.

## Pytest Layer

The Python harness is responsible for the repo-level end-to-end workflow:

```bash
pytest --build
```

That command:

1. configures and builds the C++ targets
2. runs `ctest`
3. runs the Python SIL and simulator tests

For AFL++ harness validation, use:

```bash
pytest --fuzz --build-only
```

That keeps the normal `build/` flow unchanged, then configures a separate `build-afl/`
tree, builds the registered AFL++ harnesses, generates a deterministic seed corpus under
`build-afl/fuzz-corpus/`, and runs `afl-showmap` over those generated seeds.

The compiler-independent smoke gate is available even when AFL++ is not installed:

```bash
pytest --fuzz-smoke --build-only -q
```

It builds all three harnesses in `build-fuzz-smoke/`, regenerates the registered corpus, and runs
the registered seeds. The seed formats can select and mutate cases from the canonical transfer
catalog. AFL++ remains the instrumentation/coverage gate when its tools are available.

Key files:

- `conftest.py`
  owns the `pytest --build` options, CMake targets, and CTest workflow
- `tests/python/conftest.py`
  owns process management, binary discovery, and Python test fixtures
- `tests/fuzz/registry.py`
  registers the AFL++ targets, corpora, and `@@` command lines used by both pytest and
  `tools/run_afl.py`
- `tests/python/test_udp_bridge.py`
  verifies the production UDP bridge transport and peer behavior
- `tests/python/test_sil_loop.py`
  verifies the `sil_app` control path with injected tick/IMU traffic
- `tests/python/test_sim_scenarios.py`
  is the shared behavioral source of truth. It evaluates the maintained scenarios against both
  explicit model/PID pairs and keeps transport/actuator-specific tests separate
- `tests/python/conftest.py`
  writes the machine-readable and human-readable behavioral matrix under `build/sim/`
- `tests/python/test_simulator_main_artifacts.py`
  checks protocol behavior, stride-invariant summaries, and exact direct-versus-real-UDP timeline
  hashes for a representative transfer scenario
- `tests/python/test_run_artifacts.py`
  checks artifact summarization and hardware-log parsing

### Large-angle brace recovery

The simulator's brace is a one-sided compliant pitch-torque fixture. It has no
vertical coordinate, contact geometry, or solved vertical reaction. On the
horizontal simulator floor the vertical balance is therefore

$$
N_L+N_R=Tg,
$$

both while the brace torque is active and after release; body pitch does not
introduce a $\cos\theta$ wheel-load factor. A future force-resolved brace must
instead solve its vertical reaction and use
$N_L+N_R=Tg-N_{brace}$. This fixture convention is common simulator logic,
while each actuator profile owns how it solves or applies tire contact force.

The production high-angle end-to-end regression is
`test_production_controller_recovers_from_67_degree_brace_over_ipc` in
`tests/python/test_sim_scenarios.py`. Pytest launches a clean simulator binary
and configures, commands, and observes the run only through the public UDP IPC
contract. It runs the real controller and `MotorRunner` path after estimator
settling, with `2.0 A`, `12.6 V`, a `48,000 SPS` controller cap, `mu=1`, and a
physical `0.200 kg` ballast contribution at `-3 mm` applied consistently to
total mass, first mass moment, and pitch inertia. The reflected start command
carries independent total-mass, first-moment, pitch-inertia, current, and
bus-voltage overrides. Reflected telemetry reports the applied values plus
traction, slip, cycle-slip, torque, and voltage-saturation diagnostics needed
for black-box acceptance.

The production enable path permits an explicit, direction-valid held forward
command to re-arm in the known fallen brace band (`60–70 deg`) when absolute
pitch rate is at most `30 deg/s`. There is no separate re-arm exception around
`40 deg`: an unbraced 40-degree cold start races estimator settle against
falling and is not the same maneuver. Once armed above the normal fallover
angle, authority continues only while the command remains direction-valid,
pitch stays within `70 deg`, and outward motion is no more than the `5 deg/s`
tolerance. These are continuously evaluated Boolean gates, not a recovery
phase, trajectory, or persistent recovery state. Inside the normal safe
region, ordinary enable semantics apply.

`SimulatorRunnerTest.ProductionControllerRecoversFromSixtySevenDegreeBrace`
is the focused in-process companion check. These fixtures are
controller/actuator acceptance evidence; they do not change nominal electrical
constants and do not imply that the tune is hardware-validated.

### Momentum recovery experiment

The host runner opts into `RateControllerCore` momentum recovery for the
`brace_0` target cases and the braced starts in `acceptance` and `recovery`. The controller reads the
joystick, estimated pitch and rate, completed steps and fault state. It has
no brace-contact signal or access to simulator ground truth.

1. Require neutral controls and unchanged step counters for 250 ms in the
   existing 60–70° fallen band at up to 30°/s. A command already held during
   a fall cannot start a run-up.
2. With the stick held into the lean, request equal wheel speeds opposite the
   lean at 80,000 SPS/s up to 36,000 SPS. Check each motor's completed steps
   every 10 ms. The outer loop stays reset during the run-up.
3. After one full-speed sample, hand motor authority back to the existing
   balance loop. Its pitch error reverses the requested field. MotorRunner
   handles braking and direction switching. No motor or estimator reset occurs.
4. While still fallen, a release, direction change, turn outside the deadzone,
   missing feedback, failed tracking check or fault inhibits the maneuver.
   The one-second deadline covers run-up and exit from the high-pitch region.
   Another attempt requires neutral again. Below the shutdown angle ordinary
   balance and drive control take over.

The suite includes signed 64–69° starts, a one-second hold, noisy IMU,
half grip and ±1.5° COM offsets. Inspect `events_s.catch_command`,
`brace_release` and `stable_recovery` in the summary to distinguish reversal,
lift-off and settling. At 67° the nominal controller commands reversal at
0.46 s and crosses upright at about 0.87 s. The four-second stick hold can
take nearly 10 s from the initial request to meet the quiet recovery criterion.

Completed steps cannot confirm ground speed or rotor synchronization.
At half grip the simulated wheels slip during the run-up. A cancelled
request commands zero immediately, but the motor ramp can still cause slip
while braking. These cases and the missing brace contact forces limit the
evidence for hardware use.

## Legacy Transfer Acceptance and Artifacts

The focused four-nominal-plus-three-actuator-stress legacy transfer matrix runs in-process in `balancer_tests`.
Direct tests, the simulator service, tuner, and fuzz harnesses obtain scenarios from
`transfer_scenario_set()`; direct
tests, the tuner, and UDP transfer runs use `evaluate_transfer_scenario()` for the hard acceptance
decision. This keeps the existing CLI/protocol workflow stable while the cross-model behavioral
matrix provides the controller-development comparison.

The human-readable matrix is:

| Profile | Release cases | Push case | Drive case | Duration |
| --- | --- | --- | --- | --- |
| Nominal | `nominal_release_pos`, `nominal_release_neg` | `nominal_push_symmetric` | `nominal_drive_bidirectional` | 20 s for release/push; 23 s for drive |
| Actuator stress | `actuator_stress_release` | `actuator_stress_push_symmetric` | `actuator_stress_drive_bidirectional` | 20 s for release/push; 23 s for drive |

The source of truth is [`transfer_scenario_set()`](../../tests/simulator/evaluation/simulator_runner.cpp), and
the shared hard decision is [`evaluate_transfer_scenario()`](../../tests/simulator/evaluation/simulator_runner.cpp).
The separate `simulator_scenario_set()` APIs contain required, capability, slow-push, and tuning
scenarios; they are not additional transfer-matrix cases.

The direct C++ tests evaluate all seven cases with the shared acceptance function. The
`run_transfer_validation.py` report runs all seven through the UDP wrapper, but its per-case `passed`
field comes from a separate direct-summary acceptance call; an unexpected UDP completion reason is
also recorded as a failure. That report therefore combines UDP transport evidence with direct-model
acceptance and should not be described as an all-tick direct/UDP equivalence result. The focused
Python equivalence test compares the complete result for transfer catalog index `1` only.

The simulator service’s scenario-control traffic uses its separate UDP port `9001`. Tests of the
production `UdpBridge` on port `9000` and tests of the simulator endpoint must remain distinguishable
in fixtures, logs, and reports.

To regenerate full-rate evidence and the stable report:

```bash
python3 tools/run_transfer_validation.py --include-build-gates
```

Each invocation writes a new directory under `build/sim/transfer/` and updates
`build/sim/transfer_summary.md`. Use `--telemetry-stride N` for investigative runs; the release
evidence uses stride `1`.

Run the staged velocity-reference tuner with, for example:

```bash
./build/balancer_simulator_tuner --stage feedback \
  --base tests/data/stepper_phase_electrical_pid.conf \
  --output build/sim/velocity_reference_tuning/feedback \
  --budget 140
```

The supported stages are `feedforward`, `observer`, `feedback`, `integral`, and
`joint`. They search only translational weights while keeping the electrical
physics, estimator, inner gains, fixed COM trim, and balance/turn
ceilings unchanged. Use feedforward to check planner motion, observer to
compare the slow velocity-feedback pole against plant truth, feedback for P,
integral for bounded leaky I, and joint only after the preceding regions are
understood. Every promoted candidate must still run the complete Python
behavioral matrix.

Candidates are ordered by hard faults/falls, bounded behavior, scenario
acceptance, and continuous recovery cost including pitch/rate RMS, saturation,
velocity residual, release distance, and rebound velocity. Each run writes
`candidate_summary.csv`, `scenario_metrics.csv`, `validation_results.csv`,
`search_bounds.txt`, `best_observed.pid.conf`, and a companion result note.
These files are simulator evidence and are never automatic authorization to
apply a configuration to hardware.

Artifacts are written under:

```text
build/sim/<run_id>/
```

Each preserved run contains:

- `timeline.csv`
- `metadata.json`
- `summary.json`
- `overview_plot.svg`
- `actuator_plot.svg`

These are generated by `tests/python/support/run_artifacts.py`.

You can also inspect a run or captured runtime telemetry with:

```bash
python3 tools/analyze_timeline.py build/sim/<run_id>/timeline.csv --summary-json
```

That reports:

- estimator pitch lag (`raw_acc_pitch_deg` -> `fused_pitch_deg`)
- estimator pitch-rate lag (`gyro_pitch_rate_dps` -> `filtered_pitch_rate_dps`)
- actuator/feedback lag (`u_sps` -> `raw_completed_velocity_sps` /
  `corrected_axle_velocity_sps`)

## Captured Reference Data

`tests/data/` contains captured hardware logs and parser fixtures. They are used for:

- parser robustness
- broad data sanity checks
- range/cadence inspection

They are not treated as golden replay traces for the simulator.

## What Each Layer Proves

- C++ tests prove the local math, contracts, service glue, and complete transfer matrix.
- `sil_app` tests prove the production UDP-facing message-bus runtime is alive and coherent.
- focused UDP tests prove wire behavior, artifact generation, telemetry downsampling, and exact
  timeline equivalence with the direct engine for the representative transfer case they exercise.
- AFL++ harness validation proves the fuzz targets still build, execute, and produce coverage on their seed corpora without changing the normal pytest gate.

For the deeper simulator and control scenario, read [StepperPhaseElectrical](stepper_phase_electrical.md). For the SIL-specific transport path, read [SIL Guide](sil_guide.md).
