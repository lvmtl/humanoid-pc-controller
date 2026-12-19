"""Receive-only bench operations for a single motor."""

import json
import math
from dataclasses import asdict, dataclass
from statistics import median
from time import monotonic

from .bus import deadline
from .damiao import Profile


@dataclass(frozen=True)
class Calibration:
    profile: Profile
    source: str
    zero_rad: float

    def __post_init__(self):
        if (
            not isinstance(self.source, str)
            or not self.source
            or type(self.zero_rad) not in (float, int)
            or not abs(self.zero_rad) <= self.profile.p_max
        ):
            raise ValueError("invalid calibration")

    def position(self, motor_rad):
        if not math.isfinite(motor_rad) or abs(motor_rad) > self.profile.p_max:
            raise ValueError("invalid motor position")
        return self.profile.direction * (motor_rad - self.zero_rad)

    def save(self, path):
        path.parent.mkdir(exist_ok=True, parents=True)
        with path.open("x", encoding="utf8") as stream:
            json.dump(
                dict(version=1, **asdict(self)), stream, indent=2, allow_nan=False
            )
            stream.write("\n")

    @classmethod
    def load(cls, path, profile, source):
        data = json.loads(path.read_text(encoding="utf8"))
        if (
            not isinstance(data, dict)
            or set(data) != {"version", "source", "profile", "zero_rad"}
            or data["version"] != 1
            or data["profile"] != asdict(profile)
            or data["source"] != source
        ):
            raise ValueError("calibration version, profile or source mismatch")
        return cls(profile, source, data["zero_rad"])


def sample(motor, count, timeout, emit=None, calibrating=False):
    if not 1 <= count <= 10000:
        raise ValueError("samples must be 1..10000")
    end = deadline(timeout)
    frames = []
    for i in range(count):
        if emit:
            emit(i)
        remaining = end - monotonic()
        try:
            if remaining <= 0:
                raise TimeoutError
            f = motor.read(remaining)
        except TimeoutError:
            raise TimeoutError(
                f"received {i}/{count} matching frames. Check interface, IDs and periodic feedback."
            ) from None
        if f.status not in (0, 1):
            raise RuntimeError(f"motor fault: {f.label}")
        if calibrating and (f.status != 0 or abs(f.velocity) > 0.05):
            raise RuntimeError("calibration requires a stationary disabled motor")
        frames.append(f)
    return frames


def calibrate(motor, source, count=25, timeout=2, emit=None):
    if count < 5:
        raise ValueError("calibration requires at least five samples")
    p = motor.profile
    if p.v_max / 4095 > 0.05 or 2 * p.p_max / 65535 > 0.01:
        raise ValueError("insufficient encoder resolution")
    frames = sample(motor, count, timeout, emit, True)
    positions = [f.position for f in frames]
    if max(positions) - min(positions) > 0.01:
        raise RuntimeError("unstable reference position")
    return Calibration(p, source, median(positions))
