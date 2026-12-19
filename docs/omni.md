# Finch 18 omnidirectional walking

[English quick start](../README.md) · [中文快速开始](../README.zh-CN.md) · [Planner](../src/humanoid_pc/omni.py) · [Acceptance checks](../src/humanoid_pc/omni_report.py)

After installation, use one or more `--cmd VX VY WZ SECONDS` segments. The axes turn with Finch. Forward is positive X, left is positive Y, and positive yaw turns left about Z. Both simulation backends run without a display.

| Motion | Command |
| --- | --- |
| Forward | `hpc omni --cmd 0.03 0 0 6` |
| Reverse | `hpc omni --cmd -0.03 0 0 6` |
| Sidestep left | `hpc omni --cmd 0 0.007 0 8` |
| Sidestep right | `hpc omni --cmd 0 -0.007 0 8` |
| Turn left in place | `hpc omni --cmd 0 0 0.045 12` |
| Turn right in place | `hpc omni --cmd 0 0 -0.045 12` |
| Hold double support | `hpc omni --cmd 0 0 0 4` |

## Change direction without restarting

This route curves left, backs up diagonally, turns right, then holds for two extra seconds.

```sh
hpc omni --backend virtual_can --out runs/route \
  --cmd 0.035 0.007 0.045 6 \
  --cmd -0.025 -0.006 0 4 \
  --cmd 0 0 -0.04 4 \
  --cmd 0 0 0 2
```

Open `runs/route/index.html` for a top view with measured foot rotations, contact loads, clearance and lateral ZMP. The map follows the base with world X up. The CSV keeps every 2 ms sample. The JSON includes target and measured poses in meters and radians, executed commands, individual landings and check results. The CLI exits unsuccessfully if a check fails. Pass `--viewer` for a desktop window. On macOS replace `hpc` with `mjpython -m humanoid_pc` when using the viewer.

## Command contract

- Limits are ±0.035 m/s forward, ±0.007 m/s lateral and ±0.045 rad/s yaw. Each segment lasts an even number of seconds, at least two, with at most 60 seconds total. A zero twist is terminal and adds standing time.
- Commands describe the nominal motion of the neutral ankle midpoint. The controller integrates simultaneous translation and yaw along an arc. It schedules one alternating foot placement per two seconds, then two closing placements. Preparation, closing, settling and contact waits extend wall-clock and simulation duration. Instantaneous pelvis speed varies with sway.
- A complete sequence is supplied before the trial for preview. There is no live joystick input. All motion runs on the free-base MuJoCo model. Virtual CAN uses the same simulated plant and 18 virtual drives. The model assumes flat ground, ideal transmissions and simulated foot odometry. Self-collision is disabled. A separate planar sole overlap check does not cover other links.

## Feedback and validation

The planner samples each segment at step midpoints. A two-second LIPM preview generates world-frame center-of-mass targets. The inverse kinematics solver uses each foot's yaw frame. IMU tilt corrections and pressure limits rotate with estimated heading. Each landing updates the measured ankle pose error, blended into the next load transfer and removed during swing. Only joint torques drive the floating base.

The evaluator removes the rotating 34 mm pelvis offset and averages the last two seconds. It requires less than 15 mm planar error and 0.04 rad yaw error. Every step needs measured clearance, alternating support, touchdown, less than 5 mm stance drift and positive sole separation. Peak tilt must stay below 5° and ZMP RMS error below 35 mm. Final checks include double support, less than 3 mm drift and less than 1° tilt.

### Reproduce a 20-step arc

```sh
hpc omni --cmd 0.035 0.007 0.045 36 --out runs/arc
hpc omni --cmd 0.035 0.007 0.045 36 --backend virtual_can --out runs/arc_can
```

Local v0.7 measurements on Apple Silicon with Python 3.13, 44.6 simulated seconds per run. These are example results for this trajectory.

| Metric | Direct | Virtual CAN |
| --- | ---: | ---: |
| Measured steps | 20 | 20 |
| Planar endpoint error | 0.50 mm | 0.26 mm |
| Final yaw (target 1.6200 rad) | 1.6228 rad | 1.6224 rad |
| Peak tilt | 0.58° | 0.59° |
| ZMP RMS error | 16.68 mm | 16.68 mm |
| Final two-second drift | 0.53 mm | 0.53 mm |

Run `python -m pytest -q tests/test_omni.py` to exercise all six signed directions, curved motion, zero commands, invalid input, both backends and an 8 N lateral push for 80 ms during single support.
