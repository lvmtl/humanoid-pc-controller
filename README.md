# humanoid-pc-controller

[![CI](https://github.com/lvmtl/humanoid-pc-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/lvmtl/humanoid-pc-controller/actions/workflows/ci.yml)
[![Version](https://img.shields.io/github/v/tag/lvmtl/humanoid-pc-controller?sort=semver)](https://github.com/lvmtl/humanoid-pc-controller/tags)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**A simulation-first PC control framework for humanoid robotics, from joint commands and CAN feedback to bipedal locomotion and live navigation.**

Develop and evaluate a humanoid controller on a laptop before connecting physical hardware. The reference robot, Finch, stands, walks, turns and responds to live commands in MuJoCo. Import other named-hinge robots for joint-space control and floating-base balance benchmarks. Run the same controller through direct joint torque control or virtual CAN drives to study communication and tracking effects.

[Quick start](#quick-start) · [Architecture](#architecture) · [Results](#measured-results) · [Documentation](#documentation) · [Contributing](CONTRIBUTING.md)

![Finch walks one meter, takes twelve alternating steps and stops in double support](docs/walk.gif)

*Finch 18 walking through 18 virtual CAN drives at 4× playback speed.*

## V1.0 — import real open humanoid models

Load URDF or MJCF into MuJoCo, discover named joints and reuse one control interface across different hinge-tree topologies. V1.0 includes ROBOTIS OP3 (20 hinges) and Berkeley Humanoid Lite (32 hinges), with joint tracking, numeric position IK and floating-base balance trials on direct and virtual CAN backends.

```sh
hpc topology op3
hpc topology berkeley-lite
hpc topology-benchmark --out runs/open-models
```

[URDF/MJCF integration and results](docs/topology.md) · [Upstream models and licenses](docs/model-provenance.md)

## V0.9 — compare compatible robot models

Run the same locomotion and balance stack on Finch and Sparrow, two synthetic models with different geometry, mass and source joint names. The model adapter validates topology and maps roles before control starts. After completing the [installation](#quick-start), run the benchmark matrix.

```bash
hpc models
hpc models --validate sparrow
hpc benchmark --out runs/benchmark
```

The eight-trial matrix compares both models through MuJoCo and virtual CAN. Reports include raw traces, size-normalized walking errors, contact checks, step latency and model hashes. [Benchmark protocol, copy-and-run external adapter example and custom model integration](docs/benchmark.md)

## Why this project exists

Humanoid control software spans motion planning, balance, joint tracking, motor protocols and diagnostics. Testing these layers together usually requires robot-specific hardware and integration work. This repository provides a reproducible reference implementation for robotics developers, students and researchers who want to experiment with that control stack using a simulated floating-base robot.

- Exercise the same Finch controller against direct MuJoCo actuation and DaMiao-style virtual CAN feedback.
- Measure actual contacts, foot clearance, body orientation, pose error and stopping stability.
- Reproduce motor communication faults and calibration procedures without energizing motors.
- Integrate a compatible free-base model through the biped adapter or extend the fixed-base model contract.

## Quick start

Requires Python 3.11–3.13 and a C++17 compiler. On Ubuntu install `build-essential python3-dev python3-venv` for your Python version. On macOS install Xcode Command Line Tools.

```bash
git clone https://github.com/lvmtl/humanoid-pc-controller.git
cd humanoid-pc-controller
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install .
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

## Measured results

Reference trials from v0.6–v0.8 on Apple Silicon with Python 3.13 and MuJoCo 4.2.0. Measurements come from simulated motion and contact feedback.

| Trial | Direct MuJoCo | Virtual CAN |
| --- | ---: | ---: |
| One-meter walk | 12 steps | 12 steps |
| Forward displacement | 1.00001 m | 1.00002 m |
| Omnidirectional arc | 20 steps | 20 steps |
| Arc endpoint error | 0.50 mm | 0.26 mm |
| Moving-obstacle navigation | 11 steps | 11 steps |
| Navigation endpoint error | 3.57 mm | 3.67 mm |

Reproduce individual trials with the [walking](docs/walking.md), [omnidirectional](docs/omni.md) and [live navigation](docs/live.md) guides. Automated CI builds the package and exercises the controllers on Ubuntu and macOS with Python 3.11 and 3.13.

## Documentation

| Task | Command | Guide |
| --- | --- | --- |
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

- The walking adapter targets Finch-compatible geometry. The generic topology adapter validates tracking, position IK and standing on OP3 and Berkeley Lite. Other walking policies and physical locomotion require further work.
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

The Linux kernel vcan test is opt-in. See [contribution instructions](CONTRIBUTING.md), [CI workflow](.github/workflows/ci.yml) and [release history](CHANGELOG.md).

MIT licensed. Contributions to model adaptation, reproducible controller tests and hardware-independent diagnostics are welcome.
