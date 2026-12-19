# Model contract

Copy [finch.yaml](../src/humanoid_pc/assets/finch.yaml) and its sibling XML together. Use trusted local models. The YAML file has exactly three top-level fields.

| Field | Meaning |
| --- | --- |
| model | MJCF path relative to YAML. Mock ignores this file. |
| frequency | Integer 1–10000 Hz. Overrides MJCF timestep. Numerical stability depends on gains, inertia and step size. |
| joints | Unique identifier to settings mapping. Names select both hinge and motor. |

Each joint requires a two-element range in radians, positive kp in N·m/rad, nonnegative kd in N·m·s/rad, positive max_torque in N·m and positive max_speed in rad/s. Include zero in the range for mock. Use one limited hinge and one same-name direct unit-gear motor per coordinate. Keep range values identical in radians. Avoid actuator limits, external controls and extra joint force limits. XML and YAML order can differ.

Run `hpc doctor --config path/to/robot.yaml` to check mapping and one neutral step. The mock check only covers YAML and the mock backend.

## Step semantics

1. Validate complete named targets against inclusive limits. Invalid targets raise ValueError without advancing.
2. Compute `kp * (target - q) - kd * dq + bias` in C++ and clip to ±max_torque. MuJoCo supplies qfrc_bias. Mock uses zero bias, inertia 0.1 kg·m² and damping 0.4 N·m·s/rad.
3. Advance once and validate again. Nonfinite state, overspeed, position farther than 0.02 rad beyond a stop, or a MuJoCo warning latches a RuntimeError. Recreate the robot after diagnosing the fault.
4. Return post-step time, position and velocity with the command used for that interval. The torque field is commanded torque, not a sensor reading.

The supplied motion is specific to Finch. New robots need their own named targets. No step runs in the background.
