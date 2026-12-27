# Diagnose a humanoid model

Use `hpc inspect` to check whether a URDF or MJCF fits this project's simulation setup. Find a bad body name or joint range, generate a walking profile and run an optional balance or walking test. Everything runs locally. The built-in models need no network connection after [installation](../README.md#quick-start).

## Run a complete example

From any writable directory, run the following command once with a fresh output path.

```sh
hpc inspect op3 --write-profile runs/op3.yaml --support --walk --out runs/op3
```

Open `runs/op3/report.md` for the verdict and leg chains. Read `report.json` for joint limits, drive ranges and individual checks. Each requested trial writes a separate `summary.json` and 500 Hz `trace.csv` under `support/` or `walk/`. Use a different output directory for each run to keep traces separate. Existing reports are replaced. Existing YAML files are protected.

To test the same profile against simulated motor frames, run

```sh
hpc inspect --profile runs/op3.yaml --backend virtual_can --support --walk --out runs/op3-can
```

## Fix a typo and run again

From the source checkout, try the [deliberately broken OP3 profile](../examples/broken-foot.yaml). The first command should exit with status 1.

```sh
hpc inspect --profile examples/broken-foot.yaml --walk --out runs/broken
```

```text
[FAIL] FOOT_UNKNOWN  Unknown foot body 'r_ank_rol_link'.
  Fix: Did you mean r_ank_roll_link?
[BLOCKED] WALK  Static inspection failed.
```

The right foot name is missing an `l`. Confirm the correct names, write a new file and run it. The original example stays unchanged.

```sh
hpc inspect --profile examples/broken-foot.yaml --feet l_ank_roll_link r_ank_roll_link \
  --write-profile runs/fixed.yaml --out runs/repaired
hpc inspect --profile runs/fixed.yaml --walk --out runs/retested
```

Expect four measured steps and a final stop in double support. The [walking protocol](portable-walk.md#what-counts-as-walking) defines the thresholds.

## Bring your own model

Keep the model and all referenced meshes, textures and include files together. Use an upright, single-root robot with independent named hinge joints, +X forward, +Y left and +Z up. Start with a model file without scenery. Model files should come from a trusted source.

```sh
hpc inspect ./robot/robot.urdf --write-profile runs/custom.yaml --out runs/static
# For MJCF, replace the URDF path with the XML file.
```

1. Check `foot_candidates` and `leg_chains`. The inspector considers moving bodies with supported collision shapes within 5 mm of the lowest candidate sole. A unique pair is ordered by world Y. Confirm the pair visually or against the model tree. Pass `--feet LEFT RIGHT` to specify body names manually.
2. If the pair is ambiguous, the command reports `FEET_AMBIGUOUS` and exits 1. A requested draft contains two null entries. Fill them with actual names before using the profile. The adapter checks each foot separately. It accepts boxes, spheres and cylinders with a collision mask compatible with the fixture floor.
3. Check the knee seeds in radians. For a raw model the tool suggests a bend only when one knee name per leg and the limits permit just one of ±0.25 rad. A missing suggestion leaves the joint out of `seed`. Inspect the axes and supply a small bend manually when necessary. The built-in model IDs use tested profiles.
4. Review `model` in the generated YAML. External paths are relative to the profile file. Move the profile and model tree together to preserve that relationship. Keep the original mesh paths within the model.
5. Check support, then walk. If the model oscillates, inspect the traces and tune the simulation gains as described in the [porting guide](portable-walk.md#adapt-your-model).

```sh
hpc inspect --profile runs/custom.yaml --support --out runs/support-test
hpc inspect --profile runs/custom.yaml --walk --out runs/walk-test
```

For a model with no legs, use `hpc topology` or the [fixed-base tracking benchmark](topology.md). The inspection command checks the prerequisites for a two-foot simulation.

## Read a result

| Check | What it means | What to do next |
| --- | --- | --- |
| FILE, XML, ASSET, COMPILE | The loader could not construct the model | Check the filename, XML line, element, relative paths and compiler message |
| MIMIC, COUPLING, JOINT_TYPE, ROOT_COUNT | The tree requires other kinematics | Export an independent hinge tree or implement a dedicated adapter |
| EFFORT, JOINT_RANGE | A joint has invalid limits | Review the named joint in the original model |
| FOOT_UNKNOWN, FEET_PAIR, FOOT_ORDER | The selected bodies do not form the expected left/right pair | Check the suggestions and override with `--feet` |
| SOLE_MISSING, SOLE_SHAPE | A foot lacks a supported collision shape | Check the collider on the selected body and its collision mask |
| SEED_JOINT, SEED_RANGE | An IK seed is outside the leg chain or its limits | Use the joint names and limits in the report |
| INITIAL_CONTACT | Two bodies overlap by more than 1 mm at startup | Review the named shapes, joint origins and initial pose |
| IK, BASE_POSE | The neutral pose may prevent motion | Check the anchored 2 mm forward IK probe, base height and tilt |
| ENCODER_RANGE, CAN_NAME | The simulated drive cannot represent the joint | Inspect the joint details or use direct MuJoCo |
| SUPPORT, WALK | A requested dynamics experiment passed, failed or was blocked | Review the named failed checks and corresponding trace |

The inspector uses the same [actuation fixture](topology.md#use-your-own-model) as the controllers. The anchored fixture can merge fixed links, so its reported mass can differ from the floating model. An unlimited hinge uses ±π rad. A revolute URDF effort limit takes precedence over the default 5 Nm torque cap or the profile override. These assumptions are visible per joint in JSON. The position-only IK probe warns at residuals above 1 mm. It does not establish walking capability.

The virtual DM4310 profile encodes ±12.5 rad. Required encoder travel equals the joint range relative to home, multiplied by the simulated reduction. An overflow warns in direct MuJoCo and fails when `--backend virtual_can` is requested. The inspector never shortens travel to force a pass.

### Check initial contacts on Berkeley Lite

`hpc inspect berkeley-lite` reports about 36 mm of overlap between the pelvis and each hip roll collider. The warning groups multiple contact points on the same pair of bodies. The unmodified shapes remain active in simulation. The profile completes the walking experiment, but the overlap makes the result sensitive to contact modeling. Review the source geometry before using it in a different experiment.

### A real failure on Unitree G1

After the [pinned G1 checkout](portable-walk.md#test-a-third-robot-from-an-independent-checkout), run

```sh
hpc inspect --profile runs/g1-input/profile.yaml --backend virtual_can --out runs/g1-can
```

The 60 Nm profile requires a 6:1 virtual reduction. With MuJoCo 4.2.0, 17 of its 29 joints exceed the encoder interval. The left hip pitch alone needs −15.184 to +17.279 rad. The same profile completes the four-step trial in direct MuJoCo. This limitation belongs to the simulated drive model. It says nothing about the G1's physical encoders.

## Use in scripts

```python
from humanoid_pc.inspection import inspect_model

report = inspect_model("berkeley-lite", backend="virtual_can")
for item in report["checks"]:
    if item["status"] in {"FAIL", "BLOCKED"}:
        print(item["code"], item["message"], item["fix"])
raise SystemExit(0 if report["passed"] else 1)
```

Static Python calls return a dictionary without writing reports. Set `write_profile` to create YAML. Optional `support=True` and `walk=True` write trial files below `out`. The CLI also writes reports on model failures. See the [versioned JSON schema](inspection-v1.schema.json).

- **Exit 0** means all required checks passed. WARN flags assumptions to review. SKIPPED marks an unrequested trial.
- **Exit 1** means at least one check failed or a required check was blocked. A static failure blocks requested dynamics. Support and walking are independent experiments.
- **Exit 2** means an invalid command or an inaccessible report destination.

A static pass does not certify stable motion. Support uses a six-second simulation with a short lateral push. Walking uses a separate 25-second schedule. Neither experiment validates physical hardware. Review model identifiers and traces before sharing them publicly.
