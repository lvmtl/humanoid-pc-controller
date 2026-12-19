"""Stream disabled DM4310 feedback on an isolated Linux vcan0 for 60 seconds."""

import json
import subprocess
import time

from humanoid_pc.bench.bus import SocketCAN
from humanoid_pc.bench.damiao import Profile
from humanoid_pc.bench.emulator import MotorEmulator


def main():
    link = json.loads(
        subprocess.check_output(["ip", "-j", "-d", "link", "show", "dev", "vcan0"])
    )[0]
    if link["linkinfo"]["info_kind"] != "vcan" or "UP" not in link["flags"]:
        raise SystemExit("requires an isolated, active vcan0")
    with SocketCAN("vcan0", allow_tx=True) as bus:
        sim = MotorEmulator(bus, Profile.load())
        end = time.monotonic() + 60
        while time.monotonic() < end:
            sim.publish()
            time.sleep(0.01)


if __name__ == "__main__":
    main()
