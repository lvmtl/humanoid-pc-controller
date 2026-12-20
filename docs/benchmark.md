# Multi-model adapters and benchmarks

V0.9 provides a registry, a validated biped adapter and a repeatable performance protocol. Both reference models use the same contact-based walking and balance controllers.

## Quick start

```sh
hpc models
hpc models --validate sparrow
hpc benchmark --out runs/benchmark
```

The default matrix runs eight headless trials across two models, two backends and two tasks.

| Reference model | Actuated joints | Linear scale | Mass |
| --- | ---: | ---: | ---: |
| Finch | 18 | 1.0 | 31.36 kg |
| Sparrow | 18 | 0.9 | 21.72 kg |

Sparrow is a separate synthetic MJCF derived from Finch's topology with different geometry, density, mass and source role names. Both are MIT licensed.

## Integrate a model

Use a self-contained MJCF with one free base, eighteen limited hinges, direct unit torque motors, rectangular soles and a torso accelerometer and gyroscope. Start from the [reference XML](../src/humanoid_pc/assets/finch_biped.xml) and [Sparrow descriptor](../src/humanoid_pc/assets/sparrow_biped.yaml).

### Verify an external descriptor first

From the installed repository checkout, copy the complete Sparrow example to a new directory. This command uses the user-supplied descriptor path and the same execution path as a custom model.

```sh
mkdir -p my_robot
cp src/humanoid_pc/assets/sparrow_biped.xml my_robot/
cp src/humanoid_pc/assets/sparrow_biped.yaml my_robot/robot.yaml
hpc models --validate my_robot/robot.yaml
hpc benchmark --model my_robot/robot.yaml --backend both --out runs/external
```

The expected outcome is four passing trials, two per backend, with a model hash and raw traces. The files can live outside the repository. Next, replace the MJCF and edit the descriptor to match the new model.

### Describe your model

Create a YAML file next to your MJCF. The following snippet illustrates the fields and two example aliases. Include every alias needed by your own MJCF.

```yaml
name: my_biped
mjcf: my_biped.xml
scale: 0.95
aliases:
  my_left_hip_pitch: left_hip
  my_right_hip_pitch: right_hip
```

Aliases map source names to canonical roles for joints, motors, bodies, sites, geoms and sensors. Give each hinge and torque motor the same canonical name. The adapter orders the motor array by logical role. It supports uniform geometric scaling from 0.8 to 1.05, matching hinge axes, ranges and parent topology, and a mass-times-scale effort range of 0.3 to 1.1 relative to Finch.

```sh
hpc models --validate path/to/my_biped.yaml
hpc benchmark --model finch --model path/to/my_biped.yaml --out runs/custom
```

Validation checks the free root, actuator mapping, joint ranges, link geometry, soles, sensors, timestep, gravity and mass envelope. A successful rollout establishes motion performance separately.

## Protocol biped-v1

Each trial starts with a fresh model and uses a 2 ms timestep. Model size scales the pelvis initialization, pressure feedback and walking reference. Torque gains scale with mass times linear scale within the actuator envelope.

| Trial | Input | Acceptance |
| --- | --- | --- |
| Balance | 6 s neutral stance, lateral force of 2.5% of body weight for 100 ms at 2 s | Sole-only contact, peak tilt below 5°, final double support and speed below 0.02 times scale m/s |
| Walk | 0.4 times scale m, 0.08 times scale m nominal step spacing, 30 steps/min, 0.04 times scale m lift | Seven measured alternating steps, normalized position error below 5 mm, support, ZMP, final rest and foot placement checks from the [walking protocol](walking.md) |

## Outputs

- `benchmark.json` includes protocol version, environment, model SHA-256, full trial metrics and acceptance checks.
- `benchmark.csv` provides comparison metrics and `benchmark.md` provides a compact overview.
- Numbered trial directories contain `summary.json` and raw SI-unit `trace.csv` observations at 500 Hz.

The CLI exits nonzero if any trial fails. Walking targets are normalized by the model scale, so a 0.9-scale robot walks 0.36 m in this protocol. Compare the normalized endpoint and ZMP errors across model sizes. Use a fresh directory for each experiment. Step latency p95 measures control plus physics on the local host and is descriptive. Compare timing on matching hardware and software under similar load. Walking endpoint and ZMP errors are reported in reference-scale meters.

The adapter currently targets Finch-compatible geometry on a flat floor. Different kinematic layouts require a new IK and control policy. Physical hardware and hard real-time guarantees require separate validation.

## Reference results

Local Python 3.13 / MuJoCo 4.2.0 rollout. All eight benchmark trials passed. Timing is omitted here because the trials shared the host with other tests.

| Model | Backend | Task | Peak tilt (deg) | Travel (m) | Normalized error (mm) |
| --- | --- | --- | ---: | ---: | ---: |
| finch | mujoco | balance | 0.118 | — | — |
| finch | mujoco | walk | 0.369 | 0.40000 | 0.00 |
| finch | virtual_can | balance | 0.114 | — | — |
| finch | virtual_can | walk | 0.393 | 0.39999 | 0.01 |
| sparrow | mujoco | balance | 0.121 | — | — |
| sparrow | mujoco | walk | 0.332 | 0.36000 | 0.00 |
| sparrow | virtual_can | balance | 0.119 | — | — |
| sparrow | virtual_can | walk | 0.329 | 0.36000 | 0.00 |
