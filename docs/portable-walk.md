# Port a four-step walk to another humanoid

The same controller runs on OP3, Berkeley Humanoid Lite and an external Unitree G1. The model profile supplies foot bodies and an initial knee bend for inverse kinematics. The controller discovers the leg chains from the MuJoCo body tree. No joint index tables or robot-specific Python branches are needed.

For longer trials, see the [continuous walking protocol](endurance.md). The default remains four steps.

For controlled changes to step length, external force and command delay, use the [walk-v1 robustness suite](robustness.md).

## Reproduce the built-in trials

After [installation](../README.md#quick-start), run these commands from any writable directory.

```sh
hpc portable-walk op3 --out runs/op3
hpc portable-walk op3 --backend virtual_can --out runs/op3-can
hpc portable-walk berkeley-lite --out runs/lite
hpc portable-walk berkeley-lite --backend virtual_can --out runs/lite-can
```

Each folder contains a 500 Hz trace and a JSON report with the model hash, profile, measured steps and acceptance checks. The process exits with a nonzero status if a check fails. The built-in [OP3](../src/humanoid_pc/assets/walking/op3.yaml) and [Lite](../src/humanoid_pc/assets/walking/berkeley-lite.yaml) profiles each have three fields.

## Native walking

Use `hpc portable-walk op3 --steps 50 --fast --out runs/native-op3` for the [v1.8 native benchmark](performance.md#native-walking-in-v18). The same flag works with the packaged Lite endurance profile. Direct MuJoCo, contiguous joint order, zero heading gain and no global MuJoCo callbacks are required. For virtual CAN, heading feedback, diagnostics or an unsupported build, leave out `--fast`. The reference implementation remains the default.

## Test a third robot from an independent checkout

The [G1 example](../examples/g1-walk.yaml) uses the original 29-joint MJCF and its meshes from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/unitree_g1). Run from the project root. The sparse checkout keeps the source model outside this package.

```sh
mkdir -p runs/g1-input
cp examples/g1-walk.yaml runs/g1-input/profile.yaml
git clone --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git runs/g1-input/menagerie
git -C runs/g1-input/menagerie checkout 0b8773ab17a2472e819ac366cd9f73d4df352435
git -C runs/g1-input/menagerie sparse-checkout set unitree_g1
hpc portable-walk runs/g1-input/profile.yaml --out runs/g1
```

The first G1 trial with the default gains lost balance. Lowering the gains allowed one step, but the knees approached full extension during the first transfer. Increasing the crouch from 0.9% to 2.5% of initial base height kept the legs bent enough for the four-step trial. G1 uses spherical foot contacts, which the adapter now handles alongside boxes and cylinders. The G1 result covers direct MuJoCo only.

## Port Booster T1

The [T1 integration log](booster-t1.md) covers a fourth model with a separate profile and a direct MuJoCo check.

## Adapt your model

Start with `hpc inspect path/to/robot.xml --write-profile runs/custom.yaml`. The [inspection guide](inspection.md) covers automatic suggestions and profile repair. For manual setup, follow these steps.

1. Run `hpc topology path/to/robot.xml` or use a URDF path. Check the hinge names and count. Keep meshes beside the model as required by the source file.
2. Copy a profile. Set `model` to a path relative to that YAML file. Set `feet` to the left and right collision-bearing bodies. Use a neutral upright pose on level ground, one free root or a single fixed root, and independent hinge joints.
3. Set `seed` to a small bend in radians for each knee. Check axis signs in your model. The seed initializes the numerical solver only. It does not change the simulated initial pose.
4. Run `hpc portable-walk path/to/profile.yaml --out runs/custom`. Inspect load transfer and tilt in the trace. If the robot oscillates, reduce `kp` and `kd`. If a knee approaches full extension during transfer, try a modest increase in `crouch`.
5. Repeat with virtual CAN if the scaled joint ranges fit the virtual drive encoding. See the [model contract](topology.md) for the supported topology and simulated actuators.

The optional gains multiply the joint effort limits. Defaults are 8 and 0.35. The MJCF torque cap defaults to 5 Nm. URDF effort values take precedence when present. The crouch fraction defaults to 0.009 and is capped at 0.06. These values describe the simulation fixture.

## What counts as walking?

The trial lasts 25 simulated seconds. The planner alternates four swings, closes the stance and holds still. Every 10 ms a damped Jacobian solver updates the foot poses, center of mass and pelvis height. Joint torque feedback runs at 500 Hz. The nominal travel is 8.4% of initial base height.

A step requires 200 ms of continuous unloading below 1 N with the other foot carrying over 80% of body weight. The moving foot body must rise by more than 1% of base height and advance by more than 0.5%. It must carry at least 20% of body weight within two seconds of the end of that interval. The two-second window allows the next load transfer to complete after initial contact.

A pass requires four alternating measured steps, forward travel over 4% of base height, peak tilt below 5° and sole-only floor contact. During the final second each foot must carry over 20% of body weight and base speed must stay below 0.02 m/s.

## Contact handling across MuJoCo versions

The Berkeley Lite model starts with overlapping hip and pelvis colliders. Before standardizing contact handling, the same direct trial reached only two measured steps on MuJoCo 3.10.0 and four on 4.2.0. The two versions generated different numbers of contact points at startup. The walking fixture now disables multi-point convex collision detection (MultiCCD) for all models while retaining collisions, joint limits and the same acceptance thresholds. This setting is specific to the portable walk. The support benchmark keeps its original solver options.

Both versions completed four measured steps on both packaged models and both backends with this setting. Inspect `mujoco` and `multiccd` in each walking summary when comparing runs. See the [initial contact warning](inspection.md#check-initial-contacts-on-berkeley-lite).

## Measured results

Local MuJoCo 4.2.0, Python 3.13, Apple Silicon. Travel is the final one-second mean base X minus the first sample.

| Model | Backend | Steps | Travel | Peak tilt |
| --- | --- | ---: | ---: | ---: |
| OP3 | Direct | 4 | 22.4 mm | 0.145° |
| OP3 | Virtual CAN | 4 | 22.5 mm | 0.143° |
| Berkeley Lite | Direct | 4 | 78.6 mm | 2.479° |
| Berkeley Lite | Virtual CAN | 4 | 78.4 mm | 2.487° |
| Unitree G1 | Direct | 4 | 60.9 mm | 2.160° |

This is a slow, short, straight walking experiment. The controller uses simulated state and ideal drives. Long-distance walking, uneven terrain and hardware operation require separate validation.
