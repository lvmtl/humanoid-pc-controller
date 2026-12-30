# Booster T1 integration

The [Booster T1 MJCF](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/booster_t1) is an external 23-hinge biped. The [model license](https://github.com/google-deepmind/mujoco_menagerie/blob/0b8773ab17a2472e819ac366cd9f73d4df352435/booster_t1/LICENSE) is Apache 2.0. The [trial manifest](benchmarks/t1-v16.json) records the source and mesh hashes, the generated profile, 28 parameter trials and the separate validation runs.

## Import and walking checks

The inspector found the two box soles on `left_foot_link` and `right_foot_link`. It proposed 0.25 rad for both knee pitch joints. The generated profile passed six seconds of support with a peak tilt of 0.305°. Walking stopped before the first measured step. The first tilt violation occurred at 1.248 s.

The first passing configuration appeared about 144 seconds after the initial inspection directory was created, based on the local file timestamps. The selected [profile](../examples/t1-walk.yaml) preserves the inferred feet and knee seeds. Its four edits set KP to 0.7, KD to 0.08, crouch to 4% of initial height and the fallback torque limit to 50 Nm. The only path edit points at the external checkout. All trials used the same model and controller.

| Test | Measured steps | Travel | Peak tilt | Result |
| --- | ---: | ---: | ---: | --- |
| Generated profile | 0 | −26.3 mm | 15.036° | Early stop |
| Selected profile | 4 | 31.4 mm | 3.582° | Pass |
| Separate endurance trial | 50 | 1.036 m | 3.897° | Pass |

The 50-step run lasted 232 simulated seconds on Apple Silicon with MuJoCo 4.2.0, Python 3.13.15 and NumPy 2.5.5. The configured virtual drive would require a range of −16.55 to +6.10 rad on both shoulder pitch joints. The encoder allows ±12.5 rad. The validated profile uses direct MuJoCo.

## Reproduce

Start from the [quick start](../README.md#quick-start) and the [pinned Menagerie checkout](portable-walk.md#test-a-third-robot-from-an-independent-checkout).

```sh
git -C runs/g1-input/menagerie sparse-checkout add booster_t1
hpc inspect runs/g1-input/menagerie/booster_t1/t1.xml --write-profile runs/g1-input/auto.yaml --out runs/t1-auto
cp examples/t1-walk.yaml runs/g1-input/t1.yaml
hpc inspect --profile runs/g1-input/t1.yaml --support --walk --out runs/t1
hpc portable-walk runs/g1-input/t1.yaml --steps 50 --out runs/t1-50
```

The first inspection writes a suggested profile. Add `--support --walk` to reproduce its walking failure. Review `runs/t1/report.md` for the support and walking checks and `runs/t1-50/summary.json` for the long trial.

## Other models checked

ToddlerBot 2XC uses equality constraints and tendons, which block import under the independent-hinge contract. Unitree H1 uses capsule soles. Its inspection exposed a foot inference error that selected hip colliders instead of the unsupported ankles. The corrected inspector now identifies the ankle bodies and reports `SOLE_SHAPE` before simulation.

## Virtual CAN profile

The original 50 Nm profile exceeds the shoulder encoder range. The [virtual CAN profile](../examples/t1-can.yaml) uses a 30 Nm cap, KP 1.3 and KD 0.14. This reduces the simulated transmission ratio from five to three and fits the encoder. The [six trials](benchmarks/t1-can.json) include the 5.44° tilt failure at KP 0.7 and the insufficient travel at KP 1.5. The selected profile passed four steps at 3.30° and 50 steps at 3.71° with 0.995 m travel. A second profile (KP 1.1, KD 0.12) also passed both horizons.

```sh
cp examples/t1-can.yaml runs/g1-input/t1-can.yaml
hpc portable-walk runs/g1-input/t1-can.yaml --backend virtual_can --steps 50 --out runs/t1-can
```
