# Current status

Working tree based on `cf99392`.

The current software comparison surface is the `StepperPhaseElectrical` plant
with the v12 velocity-reference outer loop. The old `DirectActuator` profile is
still useful as a frozen controller-capability reference, but it is not the
physical model used to judge the robot.

## Verified in the repository

- The host gate is `pytest --build`.
- The latest host run passed all 303 C++ tests and 178 Python tests.
- The latest behavioral matrix (`build/sim/simulator_behavioral_matrix.md`) reports
  27 passes for `StepperPhaseElectrical` and 25 for `DirectActuator`, with no expected failures.
- The electrical model uses the production 1/32 geometry: `6400 STEP/rev`,
  `40.448 µm/STEP`, and the root [`pid.conf`](../pid.conf) `48000 SPS` balance
  ceiling (within the `64000 SPS` pulse-scheduler ceiling in
  `src/services/main/config.h`).
- The electrical actuator model includes timestamped STEP events, magnetic
  field/rotor phase, voltage-limited winding currents, back-EMF, torque, and
  completed-step feedback. It does not convert SPS directly into force.
- The v12 controller uses a reversal-aware velocity reference, shared
  acceleration authority, velocity P feedback, optional bounded leaky I, and
  fixed COM trim. The controller does not learn trim online.
- The root [`pid.conf`](../pid.conf) uses velocity PI with a 6 s leak time.
  The [electrical benchmark profile](../tests/data/stepper_authority_pid.conf)
  exercises velocity PI at higher speed in simulation only.

## Hardware evidence and limits

The retained hardware evidence supports two important conclusions:

- the free-wheel actuator mode is approximately `93–95 Hz`, matching the
  electrical simulator fixture near `93.74 Hz`;
- zeroing `pitch_accel_gain` materially reduced the observed balance vibration,
  while reducing pitch/rate gains alone had much less effect.

The retained wood-floor neutral capture contains a bounded approximately
`2.3065 Hz` closed-loop rocking mode. It is evidence about that historical
run, not a current simulator parameter or a reason to move the electrical
actuator notch to the 93–95 Hz mode. Hardware captures are not plant-fit data
unless their manifest includes the source, PID snapshot, repository revision,
command semantics, and selection procedure.

The robot has not been authorized for unattended validation of the new outer
loop. Simulator success does not prove that a configuration is safe on the
physical robot, especially near command or balance authority limits.

## Remaining engineering question

The [fixed trim tests](testing/strategy.md#com-trim-comparison) assume
manual calibration to within 0.5°. Check the actual equilibrium after
changing the payload. Physical imbalance also affects recovery distance.
In an additional electrical simulation with 3° of COM offset and matching
trim, the 67° brace recovery took 1.58 m of travel on the harder side,
exceeding the 1 m benchmark limit. The opposite side took 0.48 m.

## Confidence boundaries

### Strong

- reflected interfaces, generated bindings, protocol documentation, and host
  build wiring;
- controller algebra, signs, reset behavior, observer validity, and telemetry
  plumbing;
- electrical geometry/current/power invariants and timestamped STEP scheduling;
- repeatable simulator behavior under the named scenarios.

### Moderate

- Raspberry Pi deployment and neutral restrained bring-up;
- the electrical model's first-order correspondence to the stepper actuator;
- the current outer-loop design under real static friction and COM bias.

### Requires hardware validation

- unrestrained balancing with the current v12 profile;
- high-gain outer-loop candidates;
- translating-push recovery and actual motor headroom;
- whether the simulator's remaining outer-loop failures are caused by friction,
  authority allocation, estimator bias, or controller architecture.

For deployment, use [Running on Raspberry Pi](Running_on_Pi.md). For common
equations and the controller law, use [Control and plant model](arch/control_plant.md);
for electrical actuator constants and profile evidence, use the
[StepperPhaseElectrical testing profile](testing/stepper_phase_electrical.md).
For retained evidence, use the [hardware data index](../data/README.md).
