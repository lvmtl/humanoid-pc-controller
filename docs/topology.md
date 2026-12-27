# URDF and MJCF model adapters

V1.0 adds a model-independent joint-space controller and numeric Cartesian inverse kinematics for branched trees of named scalar hinge joints. There is no required Finch joint count, name pattern, axis orientation or link length. A separate free-base support experiment evaluates upright balance on named feet.

## Quick start

Install the project using the repository's [quick start](../README.md#quick-start).

```sh
python examples/compare_models.py
hpc topology op3
hpc topology berkeley-lite
hpc topology-benchmark --out runs/open-models
```

The two reference robots are packaged with their original licenses, link transforms, inertial descriptions and collision geometry. Pure visual meshes are omitted to keep the benchmark portable. Source revisions and modifications are listed in [model provenance](model-provenance.md). After installing the Python package, these commands require no network, hardware or display.

| Model | Import | Actuated hinge joints | Distinct features |
| --- | --- | ---: | --- |
| ROBOTIS OP3 | MJCF | 20 | Six-axis legs, three-axis arms, two-axis head |
| Berkeley Humanoid Lite | URDF | 32 | Seven-axis legs and arms, waist yaw, three-axis neck |

## Use your own model

For automatic foot suggestions, diagnostics and profile generation, start with the [model inspection guide](inspection.md).

MuJoCo resolves local files relative to the original model file. Supply a self-contained MJCF or URDF with its referenced assets. The adapter compiles the tree, reads hinge names and axes directly, and replaces the source actuation with direct bounded joint-torque actuators for the benchmark. For URDF, effort limits come from the joint description when present. For MJCF, the benchmark uses a 5 Nm per-joint default. Existing motor transmission or mimic behavior is outside this controller's contract.

```sh
hpc topology path/to/robot.urdf
hpc topology-benchmark --model path/to/robot.urdf --out runs/custom
```

To exercise floating-base balance as well, specify the two collision-bearing foot body names. The adapter adds a free root to a fixed-root model and places its neutral stance just above the floor. Foot collision primitives must be boxes, cylinders or spheres. A stable initial upright configuration is required.

```sh
hpc topology-benchmark --model path/to/robot.xml --feet left_foot right_foot --out runs/custom-balance
```

Use Python to command named coordinates and solve a Cartesian position target.

```python
from humanoid_pc.topology import TopologyRobot

with TopologyRobot("op3", backend="virtual_can") as robot:
    target = dict(zip(robot.names, robot.home))
    robot.step(target)
    body = "r_ank_roll_link"
    xyz = robot.data.body(body).xpos.copy()
    angles, residual = robot.solve_position(body, xyz + [0.002, 0, 0])
    print(residual)
    robot.step(angles)
```

IK uses damped least squares with the compiled body Jacobian and clips each joint to its bounds. The solver returns the residual for unreachable targets and restores the initial joint state before returning. This is a position-only IK solver.

## Benchmark protocol topology-v1

The default matrix runs eight trials, two models by two backends by two tasks. Each trial starts from a fresh session and uses a 2 ms physics interval.

- **Tracking and IK**. Anchor the root and disable contact forces to isolate joint-space dynamics. Move all hinges through a smooth 0.04 rad excursion over four seconds, respecting limits. Require peak error below 0.06 rad, final RMS below 0.03 rad and Cartesian IK residual below 2 mm.
- **Floating-base balance**. Retain collision geometry, enable ground contact and hold the near-neutral pose for six seconds. Apply a lateral perturbation of 2.5% body weight for 100 ms. Require maximum tilt below 5°, no fall, sole-only ground contact, both feet supporting at least 20% body weight during the final second and final base speed below 0.02 m/s.

A computed-torque PD controller uses the joint-space mass matrix, bias forces and passive compensation. Static support force estimates use foot Jacobians and the measured center of mass. Both backends use a minimum reflected armature of 0.005 kg m² and damping of 0.05 N m s/rad, retaining larger native values. This simulated drive fixture mitigates torque quantization in lightweight links. Virtual CAN adds ideal reductions and per-joint calibrated relative encoder coordinates. It does not model actual OP3 or Berkeley electronics.

Reports include model XML SHA-256, joint names and count, software versions, mass, measured tracking and IK errors, tilt, descriptive step latency, CAN statistics and raw 500 Hz joint traces. Open `benchmark.md`, `benchmark.csv`, `benchmark.json` and individual `trace.csv` files. A nonzero CLI status indicates failed acceptance.

## Reference results

Local MuJoCo 4.2.0 on Apple Silicon. All eight trials passed.

| Model | Backend | Joint tracking RMS (rad) | Balance peak tilt |
| --- | --- | ---: | ---: |
| OP3 | Direct | 0.00903 | 0.0095° |
| OP3 | Virtual CAN | 0.00904 | 0.0094° |
| Berkeley Lite | Direct | 0.00425 | 0.6610° |
| Berkeley Lite | Virtual CAN | 0.00493 | 0.5373° |

## Scope

The generic controller supports hinge-tree import, joint tracking, position IK, static standing and small perturbations for compatible upright models. Ball joints, closed-loop mechanisms, mimic/follower constraints, arbitrary floating-base locomotion and hardware-specific actuation need dedicated adapters or policies. The existing Finch/Sparrow [locomotion benchmarks](benchmark.md) continue to validate walking. The shared four-step walking experiment is documented in the [portability guide](portable-walk.md).
