# Technical report — Adaptive Control Challenges

English technical summary of the final February 2025 academic report and its accompanying controller implementations. This is a condensed account, not a line-by-line translation of the Greek report or an independent mathematical validation.

## 1. Objective and simulation setup

The project investigates three online adaptive control techniques for uncertain nonlinear systems. The same browser-based simulation platform is used for block regulation, aircraft takeoff and aircraft landing. The block controllers receive position and velocity (`x`, `dx`) and return a scalar force. Aircraft controllers use horizontal velocity, altitude, vertical velocity, pitch, pitch rate and elapsed time as needed, and return an object containing throttle, elevator and brake commands. Each controller maintains its adaptive state between calls. Time increments in the original code are fixed constants, not measured callback intervals.

## 2. Adaptive feedback linearization

The approach attempts to compensate for nonlinear plant terms using estimated mass and slope angle (block) or estimated mass and moment of inertia (aircraft). Desired acceleration and pitch-rate dynamics are shaped using gains expressed in terms of natural frequency and damping ratio. The report motivates the adaptive laws using Lyapunov candidates; its theoretical argument does not independently establish stability of the discretized implementation with saturation and simplified dynamics.

### Block on a slope

The target position is zero. The desired acceleration in the implementation is `-omega_n^2 * position_error - 2*zeta*omega_n * velocity_error`. The force combines that acceleration with estimated gravity compensation. The estimated mass and slope angle are updated and bounded. The code uses `omega_n = 6`, `zeta = 0.8` and an adaptation increment of 0.01 s.

The report describes position tracking in approximately four seconds, with noticeable oscillation in the force signal. See the [original plots](../results/plots/block-on-slope/feedback-linearization/).

### Airplane takeoff and landing

A simplified longitudinal model is used; drag is neglected in the report's derivation. Horizontal speed is controlled through throttle, while altitude error is mapped to a limited pitch reference and elevator command. Mass and moment-of-inertia estimates are adapted and constrained. The takeoff target is 600 m altitude and 50 m/s horizontal speed. Landing uses altitude-dependent reference changes and braking near the ground.

| Parameter | Takeoff | Landing |
| --- | ---: | ---: |
| Natural frequency | 6.5 | 5 |
| Damping ratio | 1.5 | 1.2 |
| Mass and inertia adaptation gains | 0.8 | 0.5 |
| Adaptation increment (s) | 0.008 | 0.004 |

The reported takeoff trajectory approaches 600 m, but speed settles near 44 m/s. The report attributes this tentatively to difficulty tuning shared response-shaping gains. Landing is described as reaching the intended goal with a slower final descent and a mass estimate remaining at its lower bound. See [takeoff plots](../results/plots/airplane-takeoff/feedback-linearization/) and [landing plots](../results/plots/airplane-landing/feedback-linearization/).

## 3. Adaptive backstepping

Backstepping constructs intermediate virtual controls and recursive tracking errors. The adaptive implementation updates uncertain parameter estimates while using these errors to calculate actuator commands.

### Block on a slope

With `z1 = x`, the virtual velocity is `alpha = -k1*z1`, and the second error is `z2 = dx-alpha`. The input combines the recursive feedback terms and an estimated gravity term. The code uses `k1 = 3`, `k2 = 5`, adaptation gains 0.2 and 0.5, and a 0.02 s increment. Unlike the feedback-linearization block controller, this implementation does not bound its mass estimate or estimated sine of the slope angle. The report observes smoother input and a position response slightly under five seconds. See [plots](../results/plots/block-on-slope/backstepping/).

### Airplane takeoff and landing

The code uses speed and pitch errors, virtual controls and secondary errors to compute throttle and elevator. Gains are 3, 5, 4 and 6; both adaptation gains are 0.8, with a fixed 0.008 s update increment. Mass and inertia estimates are constrained. The takeoff targets are 600 m and 50 m/s. The landing variant reduces the speed reference with altitude, changes pitch reference near the ground and applies braking below 5 m.

The original report notes that takeoff approaches both targets but does not sufficiently satisfy simulator termination criteria. It describes the landing response as operating correctly. See [takeoff plots](../results/plots/airplane-takeoff/backstepping/) and [landing plots](../results/plots/airplane-landing/backstepping/). These are report observations, not newly reproduced results.

## 4. MIT rule / model reference adaptive control

The MIT rule is a gradient adjustment method: for tracking error `e` and cost `J = 0.5*e^2`, the conceptual parameter update is `dtheta/dt = -gamma*e*(de/dtheta)`. The supplied implementations include state-space reference models, sensitivity filters, custom matrix arithmetic and Euler integration.

### Block on a slope

The reference model uses `A = [[0,1],[-1,-1]]`, `B = [[0],[1]]`, identity output matrix and zero feedthrough. Position and velocity adaptation gains are 27.8 and 17.95, with an integration increment of 0.02 s. The model includes a nominal slope gravity term. Separate adaptive terms are combined into the scalar force. The extracted [original MIT plots](../results/plots/block-on-slope/mit-rule/) show state regulation, gain evolution and control inputs.

### Aircraft

The implementation separates horizontal speed, altitude, vertical speed and pitch-rate channels and uses a gain matrix to mix four adaptive signals into elevator and throttle commands. It uses a 0.002 s integration increment and clips the final actuator commands. Takeoff advances the altitude reference in 100 m steps toward 600 m, with horizontal speed reference 50 m/s. The landing variant begins with altitude reference 350 m and speed reference 50 m/s, reducing the references at altitude thresholds; the source decrements do not bring the final references exactly to zero. It also maps negative throttle demand to braking.

The original report identifies trial-and-error reference model selection as a limitation. Although the model matrices have two states, the aircraft reference realization has repeated diagonal dynamics and a single observed state; it should not be interpreted as a validated aircraft model. [Takeoff plots](../results/plots/airplane-takeoff/mit-rule/) were extracted from the report. No labeled MIT landing plots or MIT simulation recordings were present in the supplied archive.

## 5. Limitations and future work

- The reported results are individual simulation runs. Initial conditions, true plant parameters and complete experiment logs were not supplied for every controller.
- The original code uses fixed integration increments, simplified dynamics and empirically tuned gains. Real callback timing and stability under saturation require further evaluation.
- Aircraft backstepping outputs are not explicitly clipped by the controller; simulator behavior must be checked before interpreting actuator limits. Block backstepping estimates can become unbounded or approach zero. Some MIT helpers use implicit globals and duplicated or unused helper definitions; these were retained to preserve the original implementation.
- Online estimates do not necessarily converge to the true physical parameters without appropriate excitation. Reference tracking alone does not demonstrate identification accuracy.
- Future work could include consistent actuator saturation, parameter projection, systematic gain tuning, controlled repeated trials and quantitative error, effort, settling-time and success-rate comparisons.
- Local smoke tests validate callback execution on representative inputs, not dynamic stability or simulator completion.

## 6. Platform and provenance

The experiments use [Control Challenges](https://janismac.github.io/ControlChallenges/). The project archive contains the original academic report, controller source, plots, telemetry logs and recordings. This repository packages the adaptive control work in a public-facing English format. See [source notes](source-notes.md).
