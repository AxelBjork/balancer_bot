# IMU Conditioning and Pitch Attitude Design

Status: implemented in software; hardware rollout requires validation

## Purpose

This design defines a deliberately small IMU path for chassis pitch. It separates
sensor conditioning from attitude estimation and keeps all physical center-of-mass
(COM) compensation in the controller.

The design aims to:

- provide low-noise pitch, pitch-rate, and pitch-acceleration signals at the control rate;
- use the fixed sensor mounting as a configuration fact;
- avoid learned mounting angles, gyro bias learning, slow gravity recovery, and hidden
  COM trim;
- keep the IMU independent of motor feedback;
- run the same production signal path in hardware and simulation; and
- make latency, invalid-data handling, and estimator limitations explicit.

The software implementation follows this design. The stated cutoff, lever-arm, and
notch choices remain subject to the hardware validation below.

The focused estimator, service, sensor-model, and realistic closed-loop simulator
scenarios pass. Hardware balance rollout still requires the restrained validation
described below.

## Coordinate Convention

The IIO reader is the sensor-to-robot boundary. It is responsible only for:

- reading and synchronizing accelerometer and gyroscope samples;
- scaling raw values to SI units;
- applying the fixed axis permutation and inversion for the installed sensor; and
- publishing robot-axis vectors with a monotonic timestamp.

With the configured mounting:

- gravity is on robot `-Z` while upright;
- robot pitch rate is the mapped gyroscope `Y` component; and
- signed full-circle gravity pitch is `atan2(-ax, -az)`.

There is no residual software mounting offset. If the physical mounting or axis map
changes, the fixed mapping must be changed and verified rather than learned online.

## Signal Path

At the current 833 Hz IMU output data rate, the production path is:

```text
ISM330DHCX IIO accelerometer ─┐
                             ├─ scale, synchronize, fixed axis map
ISM330DHCX IIO gyroscope ────┘

mapped gyro ── ISM330 LPF1 ── pitch gyro notches ──┬─ pitch rate
                                                  ├─ derivative ── LPF ── pitch acceleration
                                                  └─ integration ── bounded correction ── pitch
                                                                          ↑
mapped acceleration ── 2-pole LPF ── optional lever-arm correction ── gravity pitch
```

The production filter configuration is:

| Signal | Filter | Initial cutoff |
| --- | --- | ---: |
| Accelerometer | PX4 two-pole low-pass | 15 Hz |
| ISM330 gyro LPF1 | Chip-side digital low-pass, enabled at 833 Hz | 140 Hz |
| Pitch gyro rate | Fixed notches, center / bandwidth | 26.9 / 10 Hz, 33.4 / 25 Hz, 14 / 4 Hz |
| Pitch gyro derivative | Derivative followed by low-pass | 10 Hz |
| Gravity attitude correction | Circular complementary correction | 0.5 Hz, ±2.5° innovation |

The production IMU filter values are compiled constants in `Config`, not PID-file or runtime
estimator parameters. The notch coefficients are initialized once when the estimator is
constructed. Timestamp-dependent derivative alpha is still refreshed per sample so normal sample
timing jitter retains its existing behavior; its fixed 10 Hz time constant is calculated once.

The ISM330 LPF1 setting is written and read back through the sensor's I2C parent because the
Pi `st_lsm6dsx` IIO driver does not expose the LPF1 register as a sysfs control. At this ODR the
device's mandatory LPF2 is approximately 267 Hz; the configured LPF1 is the 140 Hz chip-side
high-frequency conditioning stage. The reader also verifies normal high-performance gyro mode
(`CTRL7_G.G_HM_MODE=0`). The 70 mm
lever-arm correction is compiled off by default. The accelerometer cutoff rejects the broad
75–177 Hz stepper-vibration band seen in hardware captures. Gyro prediction carries dynamic
pitch, while the bounded gravity path limits abrupt apparent-angle changes caused by
translation. These are signal-conditioning settings, not PID tuning parameters.
Changes must be supported by measured noise and phase and group-delay results.

### Exact rate-filter response reference

The gyro samples used for both pitch prediction and rate feedback pass through
the same three notches. The table covers the software filters at 833 Hz and
excludes sensor, transport and actuator delays. The latency tests evaluate
the implemented float coefficients and calculate group delay analytically
as `-Im((dH/dw)/H) / Fs`.

| Frequency | Gain | Phase | Phase delay | Group delay |
| ---: | ---: | ---: | ---: | ---: |
| 2 Hz | −0.0198 dB | −6.583° | 9.144 ms | 9.322 ms |
| 5 Hz | −0.1390 dB | −17.378° | 9.654 ms | 10.983 ms |
| 10 Hz | −1.0663 dB | −45.705° | 12.696 ms | 25.167 ms |

The previous pair of notches had 7.88 ms phase delay at 5 Hz and 10.00 ms
group delay at 10 Hz. The added group delay near the 14 Hz notch makes
9–11 Hz a priority for hardware checks. These numbers alone cannot establish
closed-loop stability.

The repository already vendors suitable PX4 primitives:

- [`LowPassFilter2p.hpp`](../../src/px4_stub/src/lib/mathlib/math/filter/LowPassFilter2p.hpp)
- [`NotchFilter.hpp`](../../src/px4_stub/src/lib/mathlib/math/filter/NotchFilter.hpp)
- [`FilteredDerivative.hpp`](../../src/px4_stub/src/lib/mathlib/math/filter/FilteredDerivative.hpp)

The wrappers used by the IMU service should expose sample rate and cutoff explicitly,
reset deterministically, and contain no attitude-specific recovery modes.

## Pitch Estimate

Conditioned acceleration supplies a full-circle gravity reference:

```text
gravity_pitch = atan2(-ax_filtered, -az_filtered)
```

Each normal sample predicts pitch from the filtered gyro and actual timestamp delta.
The wrapped gravity innovation is clamped symmetrically to ±2.5 degrees and applied
with a fixed 0.5 Hz correction:

```text
predicted_pitch = wrap(pitch + pitch_rate_filtered * dt)
innovation = wrap(gravity_pitch - predicted_pitch)
bounded_innovation = clamp(innovation, -2.5°, +2.5°)
pitch = wrap(predicted_pitch + (1 - exp(-2π * 0.5 Hz * dt)) * bounded_innovation)
```

There is no dwell, ramp, adaptive recovery mode, learned bias, mounting correction,
or motor input. The bound limits how quickly translational acceleration can steer
attitude, while the fixed correction prevents unbounded gyro drift.

The IMU is approximately 70 mm from the axle. If testing shows that rotational
lever-arm acceleration is material, it may be removed using IMU-only measurements:

```text
A = ax_filtered - 0.070 * pitch_acceleration_filtered
B = az_filtered + 0.070 * pitch_rate_filtered²

pitch = atan2(-A, -B)
```

This correction must be independently switchable for validation. It must not depend
on motor position, motor speed, completed steps, controller state, or an estimated
pitch. If it does not improve restrained hardware measurements across both pitch
directions, it should be removed.

The accelerometer magnitude is a diagnostic and validity input, not a source for a
slow recovery state. The production path accepts pitch-plane specific force from
`0.1g` through `3.5g`; non-finite or out-of-range input invalidates and resets the
sample. Ordinary dynamic acceleration inside that range remains observable in
telemetry rather than being reinterpreted as a missed rotation.

## Filter State Is Not Calibration State

The low-pass and complementary filters retain bounded signal-processing state. This
is different from learning a calibration offset:

- the filters have unity DC gain;
- their state is bounded by the recent input;
- gyro angle state is corrected continuously rather than allowed to drift freely;
- they do not estimate gyro bias or mounting orientation;
- they do not alter COM trim; and
- old startup input decays according to the configured cutoff rather than permanently
  changing the estimate.

On the first valid sample, the accelerometer and chip-conditioned gyro notches are reset to that sample,
while the fused pitch state starts at zero. Duplicate or backward timestamps and
non-finite input invalidate and reset the path. A gap longer than four nominal sample
periods reseeds from the current sample with zero derivative and a zero pitch state.
Invalid input is never fed through the filter as a numeric value.

## Bounded Gyro/Gravity Fusion

PX4 commonly conditions gyro and accelerometer data before an attitude estimator. Its
rate-control path uses filtered angular velocity and a separately filtered derivative.
That part is useful here.

A PX4-style attitude estimator, gyro-bias learner, or EKF remains outside this design.
The estimator carries gyro angle between samples and applies only the fixed bounded
gravity correction above. A constant gyro bias therefore creates a bounded
steady-state error rather than monotonic drift. No estimated bias or mounting state
is retained.

## Fundamental Observability Limit

An accelerometer measures specific force, not gravity alone. A pure IMU cannot
algebraically distinguish chassis tilt from sustained horizontal vehicle acceleration.
For example, forward acceleration changes `ax` and therefore changes gravity-derived
pitch even if the chassis angle is fixed.

Low-pass filtering and bounded innovation can reduce the dynamic effect of vibration
and translation. They cannot solve the DC ambiguity.

Consequently:

- translational acceleration may produce an apparent pitch error;
- tests must not expect exact chassis pitch during arbitrary translation from this
  estimator;
- the simulator must preserve translational specific force rather than hiding it; and
- persistent low-frequency translation can still require an independent reference.

Possible future choices, each requiring a separate design decision, are:

1. accept the bounded apparent tilt during translation; or
2. add an independent vehicle-motion or attitude reference.

Motor feedback must not be routed into the IMU service to conceal this ambiguity.

## Motor Vibration and Notch Filtering

The [vibration sweep](../testing/simulator_behavioral_matrix.md#isolated-gyro-vibration-sweep)
documents the signed motion windows and measured gyro bands from run 3544156831.
A 14 Hz notch targets the strong 11–17 Hz band during rough travel. The two
higher notches retain their original centers. Narrowing their bandwidths limits
phase delay at 5 Hz. The response tests require at least 15 dB of rejection
at 25.9, 27.9, 32.4 and 34.4 Hz.

The electrical simulator also checks a two-second burst during ±0.4 m/s
travel. Five equal-power tones from 11 to 18 Hz have fixed random phases,
30°/s nominal combined RMS, and 100 ms raised-cosine edges. The regression
checks actual chassis motion during and after the burst, estimated rate,
motor limiting and speed tracking. The capture contains closed-loop motion,
so the 14 Hz component could include harmonics of slower rocking. The new
filter still needs hardware validation. In particular, check for growth
around 11–12 Hz and 22 Hz. Separate ±0.4 m/s sweeps with 60°/s RMS tones
showed increased chassis motion at those frequencies even as the response
at 14 Hz improved.

To confirm the mechanical source of a candidate mode on hardware,

1. capture controller-disabled IMU data with the robot restrained;
2. measure spectra with motors de-energized and at several fixed positive and negative
   step rates;
3. identify a narrow, repeatable peak that remains inside a useful notch range; and
4. measure the resulting attenuation and phase effect on the pitch-control band.

The production implementation uses three fixed notches. Dynamic notch tracking,
FFT-based adaptation, and motor-command coupling are out of scope.
Mechanical vibration reduction remains preferable when practical.

## Service and Controller Boundary

`Ism330IioReader` publishes synchronized, scaled, robot-axis sensor samples and their
timestamps. It does not compute pitch.

`ImuService` owns sensor filtering, bounded complementary pitch, and IMU validity. It
does not subscribe to motor feedback.

The controller consumes:

- bounded complementary pitch;
- notch-conditioned pitch gyro rate;
- filtered pitch gyro derivative; and
- sample validity and timestamp.

COM trim remains exclusively in the controller. This design does not change the PID
schema, motor-SPS feedback convention, controller structure, or public telemetry wire
schema.

Non-finite or invalid current IMU data clears the controller's usable IMU sample
immediately so the existing no-IMU safe-zero behavior applies on the next control
tick.

## Simulator Contract

The simulator must exercise the production `ImuService` path rather than implement a
second estimator. Its virtual sensor should publish samples at the configured IMU
rate and use the same axes, units, timestamps, filter configuration, and reset rules
as hardware.

`imu_pitch_lag_s` represents only an explicitly requested additional transport delay.
Nominal simulator profiles add no delay on top of the production filters.

The `DirectActuator` profile is an ideal force reference for controller behavior, not a
sensor-fidelity hardware model. It uses the production estimator and locked structural
notches but intentionally omits the chip-side ISM330 LPF1 stage; its high-speed reference
envelope is therefore bounded separately. `StepperPhaseElectrical` includes the 140 Hz
LPF1 model when evaluating the hardware-like actuator path.

The simulated accelerometer must include:

- gravity in the mapped robot frame;
- vehicle translational specific force;
- the configured IMU lever-arm acceleration;
- representative noise and quantization; and
- optional measured vibration injected before production filtering.

The simulated gyroscope must include angular rate, representative noise, and any
explicit test bias. A constant bias may affect reported rate and create a bounded
pitch offset, but it must not create monotonic pitch drift.

Simulator assertions should distinguish true chassis pitch from apparent
accelerometer pitch. A translation test should verify the expected ambiguity rather
than require an impossible exact attitude reconstruction.

## Validation

### Unit and integration tests

Tests should cover:

- static upright and symmetric positive/negative pitch;
- full-circle output and crossing `-pi`/`pi`;
- deterministic initialization and reset with no persistent startup offset;
- filter DC gain, step response, attenuation, and finite output;
- gyro-rate and derivative filtering in both directions;
- optional lever-arm correction in both directions;
- non-finite input and timestamp discontinuities;
- constant gyro bias with bounded, non-growing pitch error;
- motor-vibration injection before the filters; and
- translational acceleration changing apparent pitch without introducing learned
  state or history dependence.

Frequency-response checks should include representative points below, near, and above
each cutoff. End-to-end simulator tests should use the same production filter code.

### Hardware rollout

Hardware validation proceeds without simultaneous PID retuning:

1. With actuation disabled, record upright and restrained positive/negative pitch
   against an independent physical angle reference.
2. Repeat slow restrained rotations and compare pitch, gyro rate, and derivative for
   symmetry, lag, and noise.
3. With the robot restrained, record motors de-energized and at multiple fixed step
   rates to determine whether a notch is justified.
4. Compare lever-arm correction enabled and disabled using the same maneuvers.
5. Run restrained balance and return tests while monitoring apparent pitch, gyro
   signals, COM trim, faults, and motor commands.
6. Only after those checks, run a short neutral balance before longer operation.

Static mean error must be at most 0.5 degrees at upright and restrained positive and
negative 10 degrees. Slow bidirectional rotations must remain within 2 degrees dynamic
RMS with measured 5 Hz pitch delay below 18 ms. Dynamic interpretation must account for
the accelerometer's translation ambiguity.

## Non-Goals

This design does not include:

- online mounting-angle or gyro-bias learning;
- gyro-bias learning or adaptive gravity-recovery modes;
- motor feedback in the IMU service;
- estimator-owned COM trim;
- a PX4 attitude estimator, EKF, or dynamic notch;
- removal of real translational acceleration from simulation; or
- opportunistic controller or PID retuning.

## Open Validation Decisions

The following choices remain hardware-validation decisions:

- whether the disabled 70 mm lever-arm correction provides a measurable improvement;
- whether motor vibration contains a stable narrow peak suitable for a fixed notch;
  and
- whether bounded gyro/gravity pitch is adequate during the required vehicle translation.

The last item is an architecture boundary rather than a cutoff-tuning problem.
