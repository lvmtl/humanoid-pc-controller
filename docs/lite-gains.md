# Berkeley Humanoid Lite gain study

**Use `berkeley-lite` for the four-step benchmark and `berkeley-lite-endurance` for nominal long walks.** The original gains remain the default because the lower proportional gain increased tracking error beyond the published tolerance. The separate endurance profile has three successful 50-step repetitions per backend in the [v1.3 study](endurance.md).

The [v1.4 manifest](benchmarks/lite-v14.json) records the model fingerprint, gain pairs, environment, individual verdicts, event timing and trace hashes. All experiments ran on Apple Silicon with Python 3.13.15, MuJoCo 4.2.0 and NumPy 2.5.5. The short and prefilled batches ran directly from the v1.4 source checkout. Its editable installation still reported package 1.2.0. The endurance and prediction batches ran from the v1.4.0 wheel. All 82 Python and asset files matched byte for byte. The manifest preserves the reported package versions and records the verified source hashes. Each cell represents one fresh simulation. The four pairs use the same Lite URDF, initial pose, foot definitions, knee seeds, gait, contact solver and scoring. Heading feedback stays at zero.

## Gain comparison

Each pair ran all seven [walk-v1 cases](robustness.md) on both backends. The 50-step tests used level ground with no external push or delay. Regressions count cases where at least one published tolerance was exceeded or an outcome deteriorated.

<!-- lite:start -->
| Group | KP | KD | Short passes | Regressions vs A | 50-step MuJoCo | 50-step virtual CAN |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A | 8 | 0.35 | 8/14 | 0 | 13/50 | 11/50 |
| B | 4 | 0.35 | 10/14 | 8 | 50/50 | 50/50 |
| C | 8 | 0.25 | 4/14 | 7 | 5/50 | 5/50 |
| D | 4 | 0.25 | 10/14 | 8 | 50/50 | 50/50 |

## Individual short trials

Each cell shows the outcome and the measured step count. The comparison uses the same backend and case in group A.

| Backend | Case | A | B | C | D |
| --- | --- | --- | --- | --- | --- |
| mujoco | nominal | PASS 4 | PASS 4 | PASS 4 | PASS 4 |
| mujoco | short | PASS 4 | PASS 4 | STOPPED 2 | PASS 4 |
| mujoco | long | PASS 4 | PASS 4 | STOPPED 3 | PASS 4 |
| mujoco | push-left | STOPPED 1 | PASS 4 | STOPPED 1 | PASS 4 |
| mujoco | push-right | PASS 4 | PASS 4 | PASS 4 | PASS 4 |
| mujoco | delay-2ms | STOPPED 0 | STOPPED 0 | STOPPED 0 | STOPPED 0 |
| mujoco | delay-6ms | STOPPED 0 | STOPPED 0 | STOPPED 0 | STOPPED 0 |
| virtual_can | nominal | PASS 4 | PASS 4 | PASS 4 | PASS 4 |
| virtual_can | short | PASS 4 | PASS 4 | STOPPED 2 | PASS 4 |
| virtual_can | long | PASS 4 | PASS 4 | STOPPED 3 | PASS 4 |
| virtual_can | push-left | STOPPED 1 | PASS 4 | STOPPED 1 | PASS 4 |
| virtual_can | push-right | PASS 4 | PASS 4 | PASS 4 | PASS 4 |
| virtual_can | delay-2ms | STOPPED 0 | STOPPED 0 | STOPPED 0 | STOPPED 0 |
| virtual_can | delay-6ms | STOPPED 0 | STOPPED 0 | STOPPED 0 | STOPPED 0 |

## Delay experiments

| Group | Backend | Case | Zero fill | First-command fill | Prediction |
| --- | --- | --- | --- | --- | --- |
| A | mujoco | delay-2ms | STOPPED 1.844 s | STOPPED 1.812 s | PASS 25.000 s |
| A | mujoco | delay-6ms | STOPPED 0.950 s | STOPPED 0.950 s | PASS 25.000 s |
| A | virtual_can | delay-2ms | STOPPED 1.786 s | STOPPED 1.790 s | PASS 25.000 s |
| A | virtual_can | delay-6ms | STOPPED 0.014 s | STOPPED 0.008 s | PASS 25.000 s |
| D | mujoco | delay-2ms | STOPPED 4.612 s | STOPPED 4.520 s | PASS 25.000 s |
| D | mujoco | delay-6ms | STOPPED 1.270 s | STOPPED 1.376 s | PASS 25.000 s |
| D | virtual_can | delay-2ms | STOPPED 4.502 s | STOPPED 4.460 s | PASS 25.000 s |
| D | virtual_can | delay-6ms | STOPPED 0.068 s | STOPPED 0.032 s | PASS 25.000 s |

## Failure timelines

Times are simulated seconds. The joint column identifies the largest absolute tracking error at the first violation. The drive event names the motor that exceeded its feedback range.

| Group | Backend | Case | First | Step and phase | Stance | Joint | Stop | Event |
| --- | --- | --- | ---: | --- | --- | --- | ---: | --- |
| A | mujoco | push-left | 9.296 | 2 lift | left | left_ankle_roll | 9.972 | tilt |
| A | mujoco | delay-2ms | 1.194 | 1 transfer | both | left_hip_yaw | 1.844 | tilt |
| A | mujoco | delay-6ms | 0.668 | 0 settle | both | left_hip_roll | 0.950 | tilt |
| A | virtual_can | push-left | 9.316 | 2 lower | left | left_ankle_roll | 9.994 | tilt |
| A | virtual_can | delay-2ms | 1.144 | 1 transfer | both | right_hip_yaw | 1.786 | tilt |
| A | virtual_can | delay-6ms | 0.014 | 0 settle | none | right_knee_pitch | 0.014 | left_knee_pitch feedback |
| B | mujoco | delay-2ms | 1.604 | 1 transfer | right | right_ankle_roll | 2.178 | tilt |
| B | mujoco | delay-6ms | 0.762 | 0 settle | right | right_ankle_roll | 0.980 | tilt |
| B | virtual_can | delay-2ms | 1.516 | 1 transfer | both | right_ankle_roll | 2.090 | tilt |
| B | virtual_can | delay-6ms | 0.050 | 0 settle | both | right_knee_pitch | 0.050 | right_knee_pitch feedback |
| C | mujoco | short | 13.906 | 3 lower | right | right_ankle_roll | 14.578 | tilt |
| C | mujoco | long | 18.644 | 4 lower | left | left_ankle_roll | 19.356 | tilt |
| C | mujoco | push-left | 9.174 | 2 lift | left | left_ankle_roll | 9.840 | tilt |
| C | mujoco | delay-2ms | 3.266 | 1 transfer | both | right_ankle_roll | 4.554 | tilt |
| C | mujoco | delay-6ms | 1.034 | 1 transfer | right | right_ankle_roll | 1.316 | tilt |
| C | virtual_can | short | 14.024 | 3 lower | right | right_ankle_roll | 14.706 | tilt |
| C | virtual_can | long | 18.452 | 4 lower | left | left_ankle_roll | 19.138 | tilt |
| C | virtual_can | push-left | 9.164 | 2 lift | left | left_ankle_roll | 9.830 | tilt |
| C | virtual_can | delay-2ms | 3.116 | 1 transfer | both | right_ankle_roll | 4.446 | tilt |
| C | virtual_can | delay-6ms | 0.014 | 0 settle | none | right_knee_pitch | 0.014 | left_knee_pitch feedback |
| D | mujoco | delay-2ms | 3.474 | 1 transfer | both | right_ankle_roll | 4.612 | tilt |
| D | mujoco | delay-6ms | 0.894 | 0 settle | left | right_hip_roll | 1.270 | tilt |
| D | virtual_can | delay-2ms | 3.134 | 1 transfer | both | right_ankle_roll | 4.502 | tilt |
| D | virtual_can | delay-6ms | 0.068 | 0 settle | none | right_ankle_pitch | 0.068 | left_shoulder_yaw feedback |
| A | mujoco | 50 steps | 63.498 | 14 lower | left | left_ankle_roll | 64.174 | tilt |
| A | virtual_can | 50 steps | 55.394 | 13 transfer | left | left_ankle_roll | 56.054 | tilt |
| C | mujoco | 50 steps | 27.582 | 6 lower | left | left_ankle_roll | 28.294 | tilt |
| C | virtual_can | 50 steps | 27.194 | 6 lift | left | left_ankle_roll | 27.862 | tilt |
<!-- lite:end -->

## What changed

Lowering KP from 8 to 4 recovered the left-push case on both backends at both KD settings. The same change eliminated nominal torque clipping in these runs. With KD 0.35, direct nominal tracking RMSE rose from 5.882 to 9.596 mrad. With KD 0.25 and KP 4 it was 8.334 mrad. The allowed increase is 2 mrad. Both lower-KP profiles exceeded it on all eight previously passing short cases. Lowering KD alone lost the short and long stride cases on both backends.

Both lower-KP groups completed 50 steps on both backends. B had the lower maximum tilt across backends (2.160° versus 2.217° for D). D had the smaller peak absolute yaw (0.0214 rad versus 0.0823 rad for B) and lower nominal tracking error. Keep D as the named endurance profile because it also has the three-repeat evidence. A and D reproduced their v1.3 trace hashes on both backends. C stopped after five measured steps on each backend.

The neutral pose has 36.12 mm of overlap between the pelvis and each hip-roll collider. The same geometry was used in all groups, so this comparison cannot quantify the effect of removing that overlap. The knee margin measures distance to the nearer joint limit. Monitor negative values and check the named joint before changing its range. All groups retained the existing bounded inverse kinematics.

The predictor completed all eight delayed walks. Both queue initialization controls stopped early in all eight matched cases. The delay experiments distinguish three mechanisms. Zero fill uses the published protocol. First-command fill repeats the first clipped command in the queue at startup. The predictor rolls a copy of the current MuJoCo state forward through the pending clipped torques and computes feedback on that state. It uses the original zero-filled queue, the current gait clock and the actual backend for dispatch. This assumes access to the full simulator state and known delay. Virtual CAN still encodes the dispatched command and checks the measured feedback. The prediction uses ideal joint torques before frame quantization.

On the original 6 ms virtual CAN trial, left knee motor speed reached 36.9083 rad/s at 0.014 s, above the 30 rad/s limit. Tilt was still below 5°. Direct MuJoCo reached the tilt threshold at 0.668 s. These are observed stop mechanisms. The candidate predictor is experimental and needs a broader disturbance evaluation before promotion.

## Reproduce and inspect

Use the [installation guide](../README.md#quick-start) and a fresh output root. The two short delay experiments are separate from the 56 gain trials.

```sh
python -m pip install . "mujoco==4.2.0" "numpy==2.5.5"
python examples/lite_gains.py short --jobs 2 --out runs/lite/short
python examples/lite_gains.py endurance --jobs 2 --out runs/lite/endurance
python examples/lite_gains.py prefill --jobs 2 --out runs/lite/prefill
python examples/lite_delay.py --jobs 2 --out runs/lite/predictive
python examples/audit_lite.py runs/lite
python examples/diagnose_walk.py runs/lite/endurance/A/mujoco/endurance
```

For one walk, add `--diagnostics` to the portable command. The original Lite profile stops early and returns a nonzero exit code.

```sh
hpc portable-walk berkeley-lite --steps 50 --diagnostics --out runs/original
python examples/diagnose_walk.py runs/original
```

The extra CSV records yaw relative to the initial pose, lateral CoM error, load-weighted foot slip, stance, planned phase, joint error, raw commands, dispatched torques, clipping and drive events at 500 Hz. Dispatched torque is the joint-space request after clipping and delay, before gearing and CAN quantization. Stance uses the 20% body-weight threshold. The summary identifies the first violation and the stop separately. The diagnosis prints the two preceding measured steps and the final five seconds at quarter-second intervals, including the exact endpoints. For early stops it uses the available interval.

The audit checks all 80 trials, including the per-joint clipping and delay sequence, raw trace scores, gain identity and diagnostic hashes. The original 28-case suite remains available through `hpc sweep --suite walk-v1`. Its reference and acceptance thresholds are unchanged.

## Synchronized 3D replay

Record both profiles with diagnostics. The original walk exits with a failure status after the tilt limit is exceeded. Run the remaining commands even after that expected failure.

```sh
hpc portable-walk berkeley-lite --steps 50 --diagnostics --out runs/original-3d
hpc portable-walk berkeley-lite-endurance --steps 50 --diagnostics --out runs/candidate-3d
python examples/compare_walk.py runs/original-3d runs/candidate-3d --out runs/lite-3d.html
```

Open the HTML locally. The view angle rotates both skeletons around the vertical axis. Each frame uses recorded body origins and parent links at 50 Hz. The shared cursor aligns the skeletons with the measurements and stops displaying each walk at its final sample. The comparison verifies pose hashes and timestamps. Older recordings retain the plots.
