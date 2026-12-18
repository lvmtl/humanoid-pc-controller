"""Opt-in Linux kernel test. Never transmit on a physical CAN link."""

import json
import os
import subprocess

import pytest

from humanoid_pc.bench.bus import SocketCAN
from humanoid_pc.bench.damiao import Damiao, Profile
from humanoid_pc.bench.emulator import MotorEmulator
from humanoid_pc.bench.tools import calibrate


@pytest.mark.skipif(
    os.getenv("HPC_TEST_VCAN") != "1", reason="requires isolated Linux vcan0"
)
def test_kernel_vcan():
    links = json.loads(
        subprocess.check_output(["ip", "-j", "-d", "link", "show", "dev", "vcan0"])
    )
    assert links[0]["linkinfo"]["info_kind"] == "vcan"
    assert "UP" in links[0]["flags"]
    p = Profile.load()
    with SocketCAN("vcan0", allow_tx=True) as a, SocketCAN("vcan0", allow_tx=True) as b:
        motor = Damiao(a, p)
        sim = MotorEmulator(b, p)
        motor.enable()
        sim.process()
        assert motor.read().status == 1
        motor.command(0.2, 0.0, 10.0, 1.0, 0.0)
        sim.process()
        assert motor.read().velocity < 0
        motor.disable()
        sim.process()
        assert motor.read().status == 0
        c = calibrate(motor, "socketcan/vcan0", emit=lambda i: sim.publish())
        assert 0.34 < c.zero_rad < 0.36
