# humanoid-pc-controller

**[简体中文](README.zh-CN.md)** · [Quick start](#quick-start) · [Walking controller](docs/walking.md) · [Contributing](CONTRIBUTING.md) · [MIT](LICENSE)

Run an 18-joint humanoid on your laptop. Finch walks one meter in MuJoCo, closes its stance and holds still. Switch between direct torque control and 18 virtual CAN drives to measure how the two paths differ.

**V0.8 live control and navigation** · [Controls and results](docs/live.md) · WASD, Xbox, latched stop, XY targets and moving obstacles.

![Finch 18 takes twelve alternating steps and stops in double support. MuJoCo simulation at four times speed.](docs/walk.gif)

*Finch 18 · Virtual CAN · 4× playback · 34.6 simulated seconds*

**Simulation only for whole-body motion.** The walking demo requires no robot, CAN adapter, ROS installation or GPU training. The separate Linux SocketCAN bench supports single-motor diagnostics. Physical walking has not been validated.

## Quick start

Use Python 3.11–3.13 and a C++17 compiler. On Ubuntu install `build-essential python3-dev python3-venv` for your Python version. On macOS install Xcode Command Line Tools.

Clone the repository and run the demo in a virtual environment.

```sh
git clone https://github.com/lvmtl/humanoid-pc-controller.git
cd humanoid-pc-controller
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install .
hpc walk --backend virtual_can
```

Open **`runs/walk_virtual_can/index.html`** in a browser. Drag the timeline to inspect foot loads, ground clearance and zero moment point (ZMP). The same directory contains `summary.json` with acceptance checks and `walk.csv` with all 500 Hz samples. Use `--out` to keep separate runs.

### Drive Finch or follow a goal

Hold WASD to move, Q/E to turn and left Shift for full speed. Space latches stop. Return to neutral and press R after settling. On Xbox use the left stick to move, right stick to yaw, B to stop and Start to reset.

```sh
hpc teleop --input keyboard
hpc teleop --input xbox
```

Run both scenarios without a display or gamepad. First test speed changes, a mid-swing stop and recovery. Then yield to a crossing cylinder and continue to the goal.

```sh
hpc teleop --input demo --out runs/remote
hpc navigate --goal 0.60 0.04 --obstacle 0.62 -1 0 0.10 0.065 --out runs/crossing
```

Open `runs/crossing/index.html` for the replay. Navigation uses known simulated obstacle motion. Direction changes take effect at the next liftoff. See [timing and limits](docs/live.md).

### Change direction with velocity commands

Curve left, reverse diagonally, turn right and stop in double support. Each segment specifies forward and left speed (m/s), yaw rate (rad/s) and duration (s).

```sh
hpc omni --backend virtual_can --cmd 0.035 0.007 0.045 6 --cmd -0.025 -0.006 0 4 --cmd 0 0 -0.04 4
```

Open `runs/omni_virtual_can/index.html` to replay. Supply segments up front in two-second increments, up to 60 seconds total. See [speed limits and validation](docs/omni.md).

<details>
<summary>Watch in a 3D window or change the gait</summary>

```sh
# macOS
mjpython -m humanoid_pc walk --backend virtual_can --viewer

# Linux desktop
hpc walk --backend virtual_can --viewer

# Shorter trial with direct MuJoCo control
hpc walk --distance 0.4 --length 0.08 --cadence 30 --lift 0.04 --out runs/short
```

Distance, nominal step length and clearance are in meters. Cadence is in steps per minute. The viewer needs OpenGL. Omit `--viewer` on a headless machine.

</details>

## What counts as a successful walk?

A step counts when the foot clears the ground, advances and reloads while the other foot supports the body. Distance uses the floating base position over the last two seconds. These results come from a local v0.6.0 simulation on Apple Silicon with Python 3.13 and MuJoCo 4.2.0.

| Measurement | Direct MuJoCo | Virtual CAN |
| --- | ---: | ---: |
| Measured alternating steps | 12 | 12 |
| Forward displacement | 1.00001 m | 1.00002 m |
| Peak torso tilt | 0.63° | 0.64° |
| ZMP tracking RMS error | 12.43 mm | 12.74 mm |
| Fore-aft position range during final 2 s | 0.44 mm | 0.54 mm |

The [walk planner](src/humanoid_pc/walk.py) uses a linear inverted pendulum model (LIPM) and two seconds of ZMP preview. [Joint control](src/humanoid_pc/gait.py) combines inverse kinematics, IMU feedback and measured foot loads. The [trial evaluator](src/humanoid_pc/walk_report.py) checks the resulting motion independently. See [assumptions and thresholds](docs/walking.md) before interpreting results. The model assumes level ground and ideal gearing.

## Explore the examples

| Goal | Command | Guide |
| --- | --- | --- |
| Walk with direct torque control | `hpc walk` | [Continuous walking](docs/walking.md) |
| Take one step, balance or march | `hpc gait --mode step` | [Finch 18 gait modes](docs/gait.md) |
| Stand from a crouch and recover from a push | `hpc stand --push 20` | [Finch 12 standing](docs/standing.md) |
| Compare joint traces on a fixed base | `hpc compare` | [Virtual buses](docs/virtual-can.md) |
| Validate a custom fixed-base model | `hpc doctor --config robot.yaml` | [Model contract](docs/configuration.md) |
| Test a simulated DM4310 motor | `hpc can demo` | [CAN bench](docs/can.md) |

## Development

Run `python -m pip install -e '.[dev]'` and `python -m pytest -q`. The Linux kernel vcan test is opt-in. See [contribution instructions](CONTRIBUTING.md), [CI configuration](.github/workflows/ci.yml) and [release history](CHANGELOG.md).
