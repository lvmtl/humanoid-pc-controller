# DM4310 single-joint CAN bench

The commands use a paired in-process bus by default. Only the virtual demo issues commands. SocketCAN CLI operations listen for existing feedback. Direct Python transmission requires explicit opt-in. This release has no hardware motion validation, external interlocks or watchdog. A passing diagnostic only describes the observed frames.

## Offline checks

```sh
hpc can demo
hpc can doctor
hpc can calibrate --samples 25 --out runs/zero.json
hpc can doctor --calibration runs/zero.json
```

The demo enables a virtual rotor, runs 500 × 2 ms updates toward 0.25 rad, then disables it. Each invocation creates a fresh fixture. Doctor and calibration start at 0.35 rad. The emulator does not model bus arbitration, electrical faults, heat or real timing. The in-process queues are independent of Linux vcan.

The JSON report includes the last frame's status, angle, velocity, torque feedback and raw MOSFET and winding temperature bytes. The diagnostic applies no temperature thresholds. Linux also reports the sysfs interface state and cumulative error counts. A pass covers the sampled frames only and does not establish that a motor is safe to enable. Sampling times out after two seconds by default. These fault-injection commands should return a nonzero exit code.

```sh
hpc can doctor --inject overcurrent
hpc can doctor --inject timeout --timeout 0.1
hpc can calibrate --inject moving --out runs/rejected.json
hpc can calibrate --inject drift --out runs/rejected.json
```

## Linux kernel test

Use an isolated Linux environment with iproute2, vcan support and no CAN gateways. Create a new virtual device. Run the following from the checkout after installing the dev dependencies.

```sh
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set dev vcan0 up
HPC_TEST_VCAN=1 python -m pytest -q tests/test_vcan.py
python examples/vcan_feedback.py
```

While the publisher runs for 60 seconds, use another activated terminal.

```sh
hpc can doctor --bus socketcan --channel vcan0
hpc can calibrate --bus socketcan --channel vcan0 --out runs/vcan.json
hpc can doctor --bus socketcan --channel vcan0 --calibration runs/vcan.json
```

After the publisher exits, remove only the temporary device you created with `sudo ip link del dev vcan0`. The integration test and publisher check that vcan0 is virtual before sending. If the kernel rejects vcan, use the in-process tests. Keep the integration test separate from the publisher to prevent unrelated feedback.

## Profile and limits

Copy [dm4310.yaml](../src/humanoid_pc/assets/dm4310.yaml) and pass `--config path.yaml`. Verify firmware mode, IDs, physical reference, direction and all full scales independently. Use standard 11-bit IDs, 8-byte classic CAN, distinct command and feedback IDs and an embedded motor ID from 1 to 15. The default scales are ±12.5 rad, ±30 rad/s and ±10 N·m. These are encoding ranges only. Gains occupy 12 bits each, 0–500 and 0–5. Driver calls use raw motor coordinates. Unsupported modes include CAN FD, register writes and permanent encoder reset.

On a configured Linux interface with periodic feedback, use `hpc can doctor --bus socketcan --channel can0 --config path.yaml`. This command sends no probe frames. It neither sets the bitrate nor puts the adapter into hardware silent mode. Listening and calibration can time out if firmware replies only to commands or stops reporting when disabled. A timeout alone cannot establish that the motor is offline.

**Software zero.** Choose a mechanical reference and set the direction in YAML. Collect feedback only while the joint is securely supported, disabled and stationary at that reference. Calibration requires at least five disabled samples, absolute speed at most 0.05 rad/s and a position range of at most 0.01 rad. It writes the median position to a new file. It cannot infer direction, mechanical limits, gear ratio or multi-turn wraparound. Recalibrate after changing the motor or reference.

The saved transform is `joint_rad = direction * (motor_rad - zero_rad)`. Loading requires a matching profile, transport and channel. The file does not identify a motor by serial number. Never reuse it after hardware changes. Use `Calibration.load(path, profile, source).position(motor_rad)` to apply a verified offset. No changes are written to the motor.

## References

- [DM4310 MIT frame layout and status fields](https://github.com/KLMmotion/Apex_doc_center/blob/main/i18n/en/docusaurus-plugin-content-docs/current/end-effectors/dm-can-protocol.md)
- [DaMiao controller examples](https://github.com/dmBots/motor-control-routine)
- [Linux CAN_RAW and virtual interfaces](https://docs.kernel.org/networking/can.html)
