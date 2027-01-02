# Changelog

## Unreleased

## 2.0.0

- Added [Humanoid Studio](docs/studio.md) for synchronized mesh replay, live simulation controls and offline reports.
- Added model import, gain screening, disturbance validation and optional video export.

## 1.9.0

- Added [automatic model adaptation](docs/adaptation.md) with backend-specific profiles and validation before YAML export.
- Unified walking controller initialization and torque dispatch across portable walking, disturbance sweeps and recovery experiments.

## 1.8.0

- Added opt-in native walking for direct MuJoCo, with the original 500 Hz control loop and full CSV recording.
- Added same-machine reference comparisons for OP3 and Lite and repeated OP3 benchmarks with trace and torque digests.
- Kept the Python path as the default, including virtual CAN, diagnostics and heading feedback.

## 1.7.0

- Added [dynamic Lite recovery](docs/dynamic-recovery.md) with online latency estimation, fractional-delay torque prediction and feedback gain adjustment.
- Added a separate `--dynamic-lite` sweep profile, paired latency experiments, full command replay checks and a frozen 30-scenario validation set.
- Retained the default walking protocol and existing fixed-delay recovery controllers.

## 1.6.1

- Added a [compatibility inventory and benchmark](docs/audit-1.6.1.md) with repeated OP3 traces, torque checks and independent CSV scoring.
- Reject incomplete walk-v1 verdicts, invalid fingerprints and inconsistent measurements before comparing runs.
- Reject empty or invalid profiling matrices before creating output.
- Added experimental fixed-delay estimation and lateral balance feedback for Lite, with independent paired trials and a ten-run recovery regression check.
- Added audited Lite recovery trials for known torque delays and a separate virtual CAN profile for Booster T1.
- Added synchronized 3D skeleton playback to walking comparisons with recorded diagnostics.
- Reduced inverse kinematics work and stored long walking traces in a fixed-size numeric buffer.

## 1.6.0

- Added a configuration-only Booster T1 example and recorded the import, support and walking checks.
- Added an offline Lite comparison with aligned plots, a time cursor and the first failure marker.
- Improved foot inference when a lower collider uses an unsupported shape.
- Cached completed stride offsets and added planner equivalence checks and performance measurements.

## 1.5.1

- Replay frozen disturbance parameters directly across platforms and check the random generator separately.
- Added scheduled platform comparisons, exploratory 100-step traces, development recovery audits and a manual release evaluation.

## 1.5.0

- Added a simulation-only support gate with a shared pause budget, explicit deadline and controlled stop.
- Published [paired recovery results](docs/recovery.md) for 30 held-out scenarios on each of five model and backend combinations.
- Added reproducible development and evaluation batches, raw-trace checks, recovery timelines and paired bootstrap intervals.
- Preserved the default walking controller and the walk-v1 scoring protocol.

## 1.4.0

- Added optional `hpc portable-walk --diagnostics` traces and a failure report with the two preceding steps and the last five seconds.
- Published the [Lite gain study](docs/lite-gains.md) with 56 short trials, eight continuous walks and 16 delay experiments.
- Retained the original default gains and the separate endurance profile after checking the tracking error tolerances.
- Added an experimental simulation predictor for known torque delays, an audit of joint commands and scheduled reproduction in CI.

## 1.3.0

- Added continuous portable walking for even step counts from 2 to 100 and a named Berkeley Lite endurance profile.
- Added independent trace auditing, first failure and stop times, solver settings, and partial trial summaries. New runs require empty output directories.
- Published three 50-step repetitions for OP3 and Lite on both backends and G1 in direct MuJoCo. Included six original Lite controls and automated checks for stale documentation.
- Added packaged endurance checks on main and a scheduled full matrix with a pinned G1 checkout.

## 1.2.0

- Added `hpc sweep` for 28 hardware-free walking trials on OP3 and Berkeley Humanoid Lite with direct MuJoCo and virtual CAN.
- Added step-length changes, timed lateral pushes and zero-initialized command delays. Reports retain partial traces and identify feedback limit trips.
- Added `hpc compare-runs` for matched controller revisions, regression exit codes and explicit handling of incompatible inputs.
- Published a reference manifest, trace verification and repeatability scripts, and scheduled cross-platform benchmark checks.

## 1.1.0

- Added `hpc inspect` and a Python API for URDF, MJCF and walking profile diagnostics. Reports include suggested repairs, per-joint drive ranges and separate support and walking results.
- Added portable YAML generation, a runnable broken-profile example and a versioned JSON report schema.
- Added initial collision warnings and standardized convex contact handling in portable walking across MuJoCo 3.10 and 4.2.
- Fixed the Finch demo entry point, corrected welded IMU readings on MuJoCo 3.10 and validated each foot collider independently.
- Added a shared four-step walking controller, YAML profiles and measured contact checks for OP3 and Berkeley Lite.
- Added spherical sole support and an external Unitree G1 reproduction example.

## 1.0.0

- Added URDF and MJCF hinge-tree import, named joint computed-torque control, numerical Cartesian IK and floating-base balance benchmarks.
- Added licensed open OP3 and Berkeley Humanoid Lite descriptions with different joint counts and topologies.
- Added eight cross-model, cross-backend trials and model provenance documentation.

## 0.9.0

- Added validated biped model descriptors, canonical role mapping and the Finch/Sparrow model registry.
- Added a size-normalized balance and walking benchmark across both simulation backends with CSV, JSON and Markdown reports.
- Added model integration documentation and cross-model regression tests.

## 0.8.1

- Clarified project purpose, architecture, reproduction instructions and simulation limits.
- Standardized all current guides and replay interfaces in English.

## 0.8.0

- Added online contact-gated walking, keyboard and Xbox inputs, a latched simulation stop and command timeout.
- Added XY goal tracking, predictive yielding and escape velocities for moving cylinders.
- Added offline mission replay, headless controller input tests and navigation trials on both simulation backends.

## 0.7.0

- Added body-frame velocity sequences for forward, reverse, lateral, turning and curved motion on both simulation backends.
- Added heading-aware balance feedback and measured foot placement correction at touchdown.
- Added yaw-aware replay, sole separation and pose checks, and headless direction and disturbance tests.

## 0.6.0

- Added continuous walking with adjustable distance, step length, cadence and lift.
- Added LIPM ZMP preview, contact-gated transitions and automatic double-support stopping.
- Added measured step events, offline replay and one-meter tests on both simulation backends.

## 0.5.0

- Added Finch 18 with hip yaw/roll and ankle roll, foot trajectory planning and contact ZMP feedback.
- Added single support, in-place marching and one forward step through MuJoCo and 18 virtual drives.
- Added offline gait replay, CSV traces, JSON acceptance checks and six backend/mode trials. Earlier Finch 12 commands remain available.

## 0.4.0

- Added free-base crouch-to-stand control with ground contacts, torso IMU estimation, CoM, sagittal FK/IK and foot-load feedback.
- Added optional horizontal perturbation, double-support checks, CSV/JSON/SVG reports and a viewer.
- Added a virtual 3:1 leg transmission for standing. Fixed-base and single-motor commands are unchanged.

## 0.3.0

- Run Finch through four in-process CAN buses and twelve MIT torque endpoints with the existing Robot interface.
- Calibrate simulated encoder offsets at initialization, route frames by ID and latch group faults on invalid feedback.
- Add simulated torso IMU readings, an optional C++ periodic worker and an interactive offline comparison report.
- Keep the single-motor SocketCAN bench separate. No physical whole-body output.

## 0.2.0

- Added classic SocketCAN and paired virtual endpoints, a DM4310 MIT driver and deterministic motor emulator.
- Added JSON diagnostics, virtual fault injection and profile-bound single-axis software zero calibration.
- Added Linux vcan regression coverage and a virtual feedback publisher. Existing Robot backends remain simulation-only.

## 0.1.0

- Added Finch, a fixed-base 12-hinge MuJoCo model, and an independent rotor backend.
- Added C++17 joint PD control with bias compensation, torque saturation and state checks.
- Added Python snapshots, YAML configuration, a diagnostic command, a viewer and CSV/SVG export.
