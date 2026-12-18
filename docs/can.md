# DM4310 single-joint CAN bench / 单关节 CAN 台架

The commands use a paired in-process bus by default. Only the virtual demo issues commands. SocketCAN CLI operations listen for existing feedback. Direct Python transmission requires explicit opt-in. This release has no hardware motion validation, external interlocks or watchdog. A passing diagnostic only describes the observed frames.

## 快速验证 / Offline checks

```sh
hpc can demo
hpc can doctor
hpc can calibrate --samples 25 --out runs/zero.json
hpc can doctor --calibration runs/zero.json
```

The demo enables a virtual rotor, runs 500 × 2 ms updates toward 0.25 rad, then disables it. Each invocation creates a fresh fixture. Doctor and calibration start at 0.35 rad. The emulator does not model bus arbitration, electrical faults, heat or real timing. The in-process queues are independent of Linux vcan.

诊断结果为 JSON。最后一帧包含状态、角度、速度、力矩反馈、MOS 和绕组温度。温度按原始字节读取，未设温度合格阈值。Linux 还读取 sysfs 接口状态与累计错误计数。报告成功仅表示本次采样通过，不能据此判断电机可以使能。采样总超时默认 2 秒，失败返回非零退出码。以下命令应失败。

```sh
hpc can doctor --inject overcurrent
hpc can doctor --inject timeout --timeout 0.1
hpc can calibrate --inject moving --out runs/rejected.json
hpc can calibrate --inject drift --out runs/rejected.json
```

## Linux kernel test / 内核虚拟总线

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

## 接口与限制 / Profile and limits

Copy [dm4310.yaml](../src/humanoid_pc/assets/dm4310.yaml) and pass `--config path.yaml`. Verify firmware mode, IDs, physical reference, direction and all full scales independently. Use standard 11-bit IDs, 8-byte classic CAN, distinct command and feedback IDs and an embedded motor ID from 1 to 15. The default scales are ±12.5 rad, ±30 rad/s and ±10 N·m. These are encoding ranges only. Gains occupy 12 bits each, 0–500 and 0–5. Driver calls use raw motor coordinates. Unsupported modes include CAN FD, register writes and permanent encoder reset.

实机监听仅适用于已配置且有现成周期反馈的 Linux 接口。使用 `hpc can doctor --bus socketcan --channel can0 --config path.yaml`。命令不发送探测帧，不配置波特率，也不会将 CAN 适配器切换为硬件静默模式。若固件只在收到命令后反馈，或失能后停止反馈，监听或标定将超时。超时无法单独证明电机离线。

**软件零点** 由用户确定机械参考位置和 YAML 方向。仅在关节已可靠支撑、失能并静止于参考位时采集。至少 5 帧，全部失能，速度绝对值不超过 0.05 rad/s，位置极差不超过 0.01 rad。取位置中位数保存到新文件。不能自动识别反向、机械限位、齿比或跨圈回绕。更换电机或改变参考位后重新标定。

The saved transform is `joint_rad = direction * (motor_rad - zero_rad)`. Loading requires a matching profile, transport and channel. The file does not identify a motor by serial number. Never reuse it after hardware changes. Use `Calibration.load(path, profile, source).position(motor_rad)` to apply a verified offset. No changes are written to the motor.

## References

- [DM4310 MIT frame layout and status fields](https://github.com/KLMmotion/Apex_doc_center/blob/main/i18n/en/docusaurus-plugin-content-docs/current/end-effectors/dm-can-protocol.md)
- [DaMiao controller examples](https://github.com/dmBots/motor-control-routine)
- [Linux CAN_RAW and virtual interfaces](https://docs.kernel.org/networking/can.html)
