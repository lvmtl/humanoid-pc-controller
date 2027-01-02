# Automatic walking profile validation

Run a model through static inspection, six seconds of support and a four-step walk with a single command.

```sh
hpc inspect op3 --auto --write-profile runs/op3.yaml --out runs/op3-check
hpc portable-walk runs/op3.yaml --steps 4 --out runs/op3-replay
hpc inspect ./robot.urdf --auto --write-profile runs/robot.yaml --out runs/robot-check
```

Use a new output directory and profile path for each attempt. The runner publishes YAML only if all required checks pass. The report includes the source digest, selection method and trial outcomes. A failed trial retains its diagnostics. For manual repair, use the [inspection workflow](inspection.md).

The [profile catalog](../src/humanoid_pc/assets/walking/adaptation.yaml) matches the source file's SHA-256 and requested backend. For example, Berkeley Lite uses the endurance gains and Booster T1 has separate direct and virtual CAN settings. The catalog hashes the model file alone. A separate simulation checks the actual model and its assets each time. A different file or unsupported backend falls back to geometric foot and knee inference with the default gains. Ambiguous geometry needs manual review.

## Validation on Apple Silicon

The [seven recorded runs](benchmarks/auto-v19.json) used MuJoCo 4.2.0 and Python 3.13.15. All seven passed support and four steps. These were known models with catalog entries. The measured times cover inspection, both trials and YAML creation under concurrent load. They exclude model downloads and dependency installation.

| Model | Direct MuJoCo | Virtual CAN |
| --- | ---: | ---: |
| ROBOTIS OP3 | 8.31 s | 17.58 s |
| Berkeley Humanoid Lite | 8.28 s | 20.96 s |
| Unitree G1 | 7.23 s | Encoder range exceeded |
| Booster T1 | 6.13 s | 13.89 s |

For the external models, use the pinned [G1 checkout](portable-walk.md#test-a-third-robot-from-an-independent-checkout) and [T1 instructions](booster-t1.md). A passing four-step profile still needs separate endurance and disturbance trials.

## Python controller interface

The portable walk, disturbance sweep and recovery experiments use the same session to initialize the robot, load gains and select the controller. The session releases the robot on exit.

```python
from humanoid_pc.portable_walk import load_profile, walking_session

source, config = load_profile("berkeley-lite-endurance")
with walking_session(source, config, "mujoco", controller="dynamic") as walker:
    raw, clipped = walker.step(0)
```

Select `baseline`, `predictive`, `adaptive` or `dynamic`. For known-delay prediction, set `delay_ticks` to the number of 2 ms intervals. The caller owns the actual delay line. Use `walker.command(tick)` and `walker.apply(torque)` when inserting a transport. The sweep and recovery runners share clipping, delay dispatch and drive-trip handling, while retaining their respective scoring protocols.
