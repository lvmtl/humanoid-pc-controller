# humanoid-pc-controller

[![CI](https://github.com/lvmtl/humanoid-pc-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/lvmtl/humanoid-pc-controller/actions/workflows/ci.yml)
[![Version](https://img.shields.io/github/v/tag/lvmtl/humanoid-pc-controller?sort=semver)](https://github.com/lvmtl/humanoid-pc-controller/tags)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**Simulate humanoid walking, test balance under disturbances and compare controllers at 500 Hz in MuJoCo.** Start with a packaged robot or inspect your own URDF or MJCF model.

[Quick start](#quick-start) · [Project site](https://lvmtl.github.io/humanoid-pc-controller/) · [Model support](#model-compatibility) · [Recovery](#test-recovery-under-disturbances) · [Benchmarks](docs/performance.md) · [Contributing](CONTRIBUTING.md)

![Synchronized skeleton replays of OP3, Berkeley Lite, Unitree G1 and Booster T1](docs/media/walking.gif)

Four independent four-step simulations, aligned by simulation time and shown at 2× speed. [Watch the video](https://lvmtl.github.io/humanoid-pc-controller/media/walking.mp4) · [Reproduce the walks](docs/portable-walk.md)

| Experiment | Measured result | Evidence |
| --- | --- | --- |
| OP3, 50 steps | **8.82 s** median across ten C++ runs on Apple Silicon | [Timing and identical trace and torque hashes](docs/performance.md) |
| Berkeley Lite, dynamic latency | **30/30** recoveries per backend with 0–15 ms simulated delay | [Validation scenarios](docs/dynamic-recovery.md) |
| OP3 and Lite, walk-v1 | **28/28** cases passed with the opt-in Lite controller | [Disturbance protocol](docs/robustness.md) |

## Humanoid Studio

![Humanoid Studio showing synchronized OP3 and Berkeley Lite simulations](docs/studio.png)

Run `hpc studio op3 berkeley-lite-endurance --out runs/pair` and open `runs/pair/studio.html` to replay synchronized walking experiments. The [Studio guide](docs/studio.md) covers live controls, comparison, video export and model validation.

## Quick start

Requires Python 3.11–3.13 and a C++17 compiler. On Ubuntu install `build-essential python3-dev python3-venv` for your Python version. On macOS install Xcode Command Line Tools.

```bash
git clone https://github.com/lvmtl/humanoid-pc-controller.git
cd humanoid-pc-controller
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install . "mujoco==4.2.0"
hpc portable-walk op3 --out runs/op3
```

Open `runs/op3/summary.json` for the four measured steps and acceptance checks. The full trace is in `runs/op3/trace.csv`. For a model inspection, run `hpc inspect op3 --support --walk --out runs/inspection`.

On Apple Silicon or Linux x86-64, try `hpc portable-walk op3 --fast --steps 50 --out runs/native50`. [Watch the timing comparison](https://lvmtl.github.io/humanoid-pc-controller/media/benchmark.mp4).

## Model compatibility

| Profile | Source | Direct MuJoCo | Virtual CAN |
| --- | --- | --- | --- |
| ROBOTIS OP3 | Packaged | 4 and 50 steps | 4 and 50 steps |
| Berkeley Humanoid Lite | Packaged | 4 steps, 50 with endurance gains | 4 steps, 50 with endurance gains |
| Unitree G1 | External | 4 and 50 steps | Encoder range exceeded |
| Booster T1 | External | 4 and 50 steps | 4 and 50 steps with a separate profile |

The [T1 integration log](docs/booster-t1.md) shows the generated profile, gain trials and limitations. For a failed walk, download the [offline Lite comparison](docs/reports/lite.html) and open it locally. It aligns the original 13-step failure and the 50-step candidate by simulation time. Generate a [synchronized 3D replay](docs/lite-gains.md#synchronized-3d-replay) from fresh diagnostics.

The [v1.8 native benchmark](docs/performance.md#native-walking-in-v18) completed 50 OP3 steps in **8.82 seconds** at the median of ten runs on Apple Silicon. Use `hpc portable-walk op3 --fast --steps 50 --out runs/native50` with MuJoCo 4.2.0 on a supported build. The default Python path is unchanged.

See the [v1.6.1 audit](docs/audit-1.6.1.md) for the command inventory, repeated OP3 benchmarks and regression checks.

## Walk for 50 steps

<!-- endurance:start -->
**15/15 nominal trials passed** in the 50-step simulation matrix. Each combination ran three times from a fresh process. Lite uses KP 4 and KD 0.25 in the candidate profile. The original gains (8, 0.35) are shown as controls. Peak tilt is the maximum across the three runs. Failure and stop times show the earliest occurrence.

| Profile | Backend | Steps in each run | Peak tilt (°) | First failure (s) | Stop (s) | Passed |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| OP3 | mujoco | 50, 50, 50 | 0.145 | — | — | 3/3 |
| OP3 | virtual_can | 50, 50, 50 | 0.145 | — | — | 3/3 |
| Lite candidate | mujoco | 50, 50, 50 | 2.207 | — | — | 3/3 |
| Lite candidate | virtual_can | 50, 50, 50 | 2.217 | — | — | 3/3 |
| G1 | mujoco | 50, 50, 50 | 2.198 | — | — | 3/3 |
| Lite original | mujoco | 13, 13, 13 | 15.024 | 63.498 | 64.174 | 0/3 |
| Lite original | virtual_can | 11, 11, 11 | 15.033 | 55.394 | 56.054 | 0/3 |
<!-- endurance:end -->

Run `hpc portable-walk berkeley-lite-endurance --steps 50 --out runs/lite-50` to reproduce the candidate trial. The [endurance report](docs/endurance.md) includes the failed trials, acceptance rules and reproduction commands.

## Inspect your own model

Use `hpc inspect ./robot.urdf --auto --write-profile runs/verified.yaml --out runs/validation` to select or infer a profile and save it after support and four-step walking checks pass. See [automatic adaptation](docs/adaptation.md) for the seven verified model and backend combinations.
```sh
hpc inspect ./robot.urdf --write-profile runs/robot.yaml
# Review the inferred feet and knee bends, then run the profile.
hpc inspect --profile runs/robot.yaml --backend virtual_can --support --walk
```

A wrong foot name produces a specific suggestion before the simulation starts.

```text
[FAIL] FOOT_UNKNOWN  Unknown foot body 'r_ank_rol_link'.
  Fix: Did you mean r_ank_roll_link?
[BLOCKED] WALK  Static inspection failed.
```

[Reproduce and fix this error](docs/inspection.md#fix-a-typo-and-run-again) · [Check an external G1 model](docs/inspection.md#a-real-failure-on-unitree-g1) · [Use inspection in Python](docs/inspection.md#use-in-scripts)

## Diagnose a failed walk

Run a portable trial with `--diagnostics` to record per-joint torque, tracking error, foot slip and support changes. The [Lite gain study](docs/lite-gains.md) compares 56 short trials and eight 50-step walks. Lowering KP recovered both left-push cases but increased tracking error. An experimental simulator predictor completed all eight delayed trials using a known command queue.

## Test recovery under disturbances

![Tilt during a changing-delay trial with a scheduled lateral push](docs/media/recovery.gif)

In this paired Lite trial, the fixed estimator stopped at 8.37 s, before the scheduled push at 8.43 s. Dynamic feedback completed all four steps. [Watch the video](https://lvmtl.github.io/humanoid-pc-controller/media/recovery.mp4) · [Replay the experiment](docs/dynamic-recovery.md#reproduce)

The [v1.7 dynamic Lite controller](docs/dynamic-recovery.md) recovered 30/30 frozen variable-delay scenarios on each backend with simulated latency from 0 to 15 ms. The opt-in `hpc sweep --dynamic-lite` profile passed 28/28 walk-v1 cases. The default sweep remains unchanged.

The [adaptive Lite controller](docs/recovery.md#adaptive-feedback-with-unknown-fixed-delay) recovered all five previous failures on both backends. It recovered 25 of 30 independent scenarios while estimating fixed torque delay from observed actuator output.

The [known-delay experiment](docs/recovery.md#known-delay-feedback-prediction) raised Lite recovery from 13 to 25 of 30 scenarios on each backend. The predictor uses a simulated command queue.

The [recovery study](docs/recovery.md) compares a bounded support pause with the original controller across 150 pairs of randomized trials. Each trial records the push, foot loads, delay, gate decisions and final outcome. The experimental gate can stop a simulation when support fails to return within 250 ms.

## Stress-test a controller

Does a controller still work when commands arrive 2 ms late? Run the same seven experiments on two robots through direct MuJoCo and virtual CAN.

```sh
hpc sweep --suite walk-v1 --jobs 2 --out runs/baseline
python examples/verify_sweep.py runs/baseline
```

| Robot | Baseline and step length | Lateral pushes | Delayed torque | Total passed |
| --- | ---: | ---: | ---: | ---: |
| ROBOTIS OP3 | 6/6 | 4/4 | 4/4 | 14/14 |
| Berkeley Humanoid Lite | 6/6 | 2/4 | 0/4 | 8/14 |

All four nominal trials passed on Apple Silicon with MuJoCo 4.2.0. The six interrupted trials are included in the [reference data](docs/benchmarks/walk-v1.json). These results describe the simulated controller and drive settings.

After installing a changed controller, run the same suite again. The comparison identifies lost passes and metric regressions, including cases where both versions finish the walk.

```sh
hpc sweep --jobs 2 --out runs/candidate
hpc compare-runs runs/baseline runs/candidate --out runs/diff
```

Open `runs/diff/report.md` for the differences. [Read the protocol and thresholds](docs/robustness.md) · [Reference manifest](docs/benchmarks/walk-v1.json)

## Compare robots

```sh
python examples/compare_models.py
```

The example sends the same one-second joint motion to both robots, first through direct MuJoCo control and then through virtual CAN. It prints the root mean square tracking error across all joints. Change the motion in [the example](examples/compare_models.py) to test your own commands.

| Model | Format | Joints | Direct (mrad) | Virtual CAN (mrad) |
| --- | --- | ---: | ---: | ---: |
| ROBOTIS OP3 | MJCF | 20 | 8.76 | 8.72 |
| Berkeley Humanoid Lite | URDF | 32 | 6.74 | 7.10 |

These are local results with MuJoCo 4.2.0 on Apple Silicon. For the full eight trials, including inverse kinematics and recovery from a lateral push, run

```sh
hpc topology-benchmark --out runs/open-models
```

Read `runs/open-models/benchmark.md` for the comparison and `benchmark.json` for the checks. Each trial includes a 500 Hz CSV trace. See the [protocol and model requirements](docs/topology.md) and [model sources and licenses](docs/model-provenance.md).

## Walk three different robots

The shared controller discovers leg joints from the model tree. The two built-in profiles specify only the model, foot bodies and knee seeds.

```sh
hpc portable-walk op3 --out runs/op3
hpc portable-walk berkeley-lite --backend virtual_can --out runs/lite
```

Both robots completed four alternating steps and stopped in double support on both backends. An independent Unitree G1 checkout also passed in direct MuJoCo after adjusting the profile. [Reproduce the trials and see the failed attempts](docs/portable-walk.md)

## Walking demo

![Finch takes twelve alternating steps and stops in double support](docs/walk.gif)

*Finch 18 walks one meter using 18 virtual CAN drives. Playback runs at 4× speed.*

```sh
hpc walk --backend virtual_can
```

Open `runs/walk_virtual_can/index.html` in a browser for the offline replay. The same directory includes `summary.json` with acceptance checks and `walk.csv` with 500 Hz measurements.

### Live control and navigation

```bash
hpc teleop --input keyboard
hpc teleop --input xbox
```

Hold WASD to translate, Q/E to turn, and left Shift for full speed. Space latches a simulation stop. Return to neutral and press R after settling. Xbox uses the left stick for translation, right stick for yaw, B to stop and Start to reset.

Without a display or controller, reproduce the input sequence and crossing-obstacle trial below.

```bash
hpc teleop --input demo --out runs/remote
hpc navigate --goal 0.60 0.04 --obstacle 0.62 -1 0 0.10 0.065 --out runs/crossing
```

Open `runs/crossing/index.html` to inspect the path and obstacle motion. Add `--viewer` for the live 3D window. See [live controls and navigation](docs/live.md).

### Omnidirectional walking

```bash
hpc omni --backend virtual_can --cmd 0.035 0.007 0.045 6 --cmd -0.025 -0.006 0 4 --cmd 0 0 -0.04 4
```

Each segment specifies forward and left velocity (m/s), yaw rate (rad/s) and duration (s). See [command limits and examples](docs/omni.md).

## Architecture

```mermaid
flowchart TD
    A[Velocity commands / keyboard / gamepad / XY navigation] --> B[Footstep and load-transfer planner]
    B --> C[Balance control and inverse kinematics]
    C --> D[Joint torque tracking]
    D --> E[Direct MuJoCo]
    D --> F[Virtual CAN motor manager]
    F --> E
    E --> G[Contact / IMU / joint state]
    G --> C
    G --> H[Acceptance metrics and offline replay]
    I[Independent single-motor diagnostics] --> J[Virtual CAN or Linux SocketCAN]
```

The walking controllers use Python, NumPy and MuJoCo, with 2 ms physics steps. The fixed-base joint tracker and paced callback loop use a C++17 extension. The CAN bench implements a DaMiao DM4310 MIT frame profile. [Model contract](docs/configuration.md) · [Virtual CAN](docs/virtual-can.md) · [CAN bench](docs/can.md)

## Finch walking and navigation results

Reference trials from v0.6–v0.8 on Apple Silicon with Python 3.13 and MuJoCo 4.2.0. Measurements come from simulated motion and contact feedback.

| Trial | Direct MuJoCo | Virtual CAN |
| --- | ---: | ---: |
| One-meter walk | 12 steps | 12 steps |
| Forward displacement | 1.00001 m | 1.00002 m |
| Omnidirectional arc | 20 steps | 20 steps |
| Arc endpoint error | 0.50 mm | 0.26 mm |
| Moving-obstacle navigation | 11 steps | 11 steps |
| Navigation endpoint error | 3.57 mm | 3.67 mm |

Reproduce individual trials with the [walking](docs/walking.md), [omnidirectional](docs/omni.md) and [live navigation](docs/live.md) guides. CI builds the package and exercises the controllers on Ubuntu with MuJoCo 4.2.0 and Intel macOS with MuJoCo 3.10.0. Both run Python 3.11 and 3.13.

## Documentation

| Task | Command | Guide |
| --- | --- | --- |
| Measure 28 cases and compare revisions | `hpc sweep` and `hpc compare-runs` | [Robustness benchmark](docs/robustness.md) |
| Diagnose a biped and generate YAML | `hpc inspect op3 --write-profile runs/op3.yaml` | [Model inspection](docs/inspection.md) |
| Import an open or custom URDF/MJCF | `hpc topology op3` | [Topology-independent adapter](docs/topology.md) |
| Register and compare compatible bipeds | `hpc benchmark` | [Benchmark and adapter](docs/benchmark.md) |
| Live control and navigation | `hpc teleop --input demo` | [Live control](docs/live.md) |
| Forward, reverse, lateral and turning motion | `hpc omni --cmd 0.03 0 0 6` | [Omnidirectional walking](docs/omni.md) |
| Continuous forward walking | `hpc walk` | [Walking controller](docs/walking.md) |
| Single support or march | `hpc gait --mode march` | [Finch 18 gait](docs/gait.md) |
| Crouch to stand and disturbance recovery | `hpc stand --push 20` | [Finch 12 standing](docs/standing.md) |
| Compare fixed-base tracking | `hpc compare` | [Virtual CAN](docs/virtual-can.md) |
| Validate a fixed-base model | `hpc doctor --config robot.yaml` | [Model contract](docs/configuration.md) |
| Single-motor diagnostics and calibration | `hpc can demo` | [CAN bench](docs/can.md) |

## Scope and limitations

- Portable walking defaults to four slow steps on level ground and accepts even step counts from 2 to 100. Physical locomotion requires further work.
- Virtual CAN models frame exchange and ideal transmissions. Physical bus timing, arbitration, electrical faults and gearbox dynamics require separate validation.
- Live navigation uses known simulated obstacle positions and velocities. It does not include camera or lidar perception, SLAM or general global path planning. Xbox behavior is tested with simulated inputs.
- The Linux SocketCAN bench supports single-motor feedback diagnostics and software zero calibration. Hardware operation requires independent validation. Simulation stop maintains balance torque and provides no physical emergency power cutoff.
- Control timing is simulated or best-effort paced. Hard real-time Linux scheduling and EtherCAT are outside the current implementation.

## Development

```bash
python -m pip install -e '.[dev]'
ruff check src tests examples setup.py
python -m pytest -q
python -m build
```

If this project helps you test a controller, consider starring it on GitHub. To share a model integration or report a failed trial, include the model source, command and summary JSON.

The Linux kernel vcan test is opt-in. See [contribution instructions](CONTRIBUTING.md), [CI workflow](.github/workflows/ci.yml) and [release history](CHANGELOG.md).

MIT licensed. Contributions to model adaptation, reproducible controller tests and hardware-independent diagnostics are welcome.
