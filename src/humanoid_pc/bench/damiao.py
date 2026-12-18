"""DM4310 MIT codec. No parameter writes or encoder zero commands."""

import math
from dataclasses import dataclass, fields
from pathlib import Path
from time import monotonic

import yaml

from ..robot import UniqueLoader
from .bus import Frame, deadline

DEFAULT = Path(__file__).parents[1] / "assets" / "dm4310.yaml"
STATUS = {
    0: "disabled",
    1: "enabled",
    8: "overvoltage",
    9: "undervoltage",
    10: "overcurrent",
    11: "MOS overtemperature",
    12: "winding overtemperature",
    13: "communication loss",
    14: "overload",
}
ENABLE = b"\xff" * 7 + b"\xfc"
DISABLE = b"\xff" * 7 + b"\xfd"


@dataclass(frozen=True)
class Profile:
    joint: str
    model: str
    motor_id: int
    feedback_id: int
    direction: int
    p_max: float
    v_max: float
    t_max: float

    def __post_init__(self):
        if (
            not isinstance(self.joint, str)
            or not self.joint.isidentifier()
            or self.model != "DM4310"
        ):
            raise ValueError("expected a named DM4310 joint")
        if type(self.motor_id) != int or not 1 <= self.motor_id <= 15:
            raise ValueError("motor_id must fit the embedded nibble (1..15)")
        Frame(self.feedback_id, b"")
        if self.feedback_id == self.motor_id:
            raise ValueError("use distinct command and feedback IDs")
        if type(self.direction) != int or self.direction not in (-1, 1):
            raise ValueError("invalid direction")
        for limit in self.p_max, self.v_max, self.t_max:
            if (
                type(limit) not in (int, float)
                or not math.isfinite(limit)
                or not 0 < limit <= 1e6
            ):
                raise ValueError("invalid protocol scale")

    @classmethod
    def load(cls, path=DEFAULT):
        data = yaml.load(Path(path).read_text(encoding="utf8"), Loader=UniqueLoader)
        if not isinstance(data, dict) or set(data) != {f.name for f in fields(cls)}:
            raise ValueError("unexpected or missing motor profile fields")
        return cls(**data)

    @property
    def layout(self):
        return (
            (16, -self.p_max, self.p_max),
            (12, -self.v_max, self.v_max),
            (12, 0, 500),
            (12, 0, 5),
            (12, -self.t_max, self.t_max),
        )

    @property
    def feedback_layout(self):
        return (*self.layout[:2], self.layout[-1])


def _encode(layout, values):
    word = 0
    for (bits, lo, hi), v in zip(layout, values, strict=True):
        if type(v) not in (float, int) or not lo <= v <= hi:
            raise ValueError(f"outside MIT range [{lo}, {hi}]")
        word = (word << bits) | int((v - lo) / (hi - lo) * ((1 << bits) - 1))
    return word.to_bytes(sum(x[0] for x in layout) // 8, "big")


def _decode(layout, data):
    word = int.from_bytes(data, "big")
    result = []
    for bits, lo, hi in reversed(layout):
        mask = (1 << bits) - 1
        result.append(lo + (word & mask) / mask * (hi - lo))
        word >>= bits
    return tuple(reversed(result))


@dataclass(frozen=True)
class Feedback:
    status: int
    position: float
    velocity: float
    torque: float
    mos_c: int
    winding_c: int

    @property
    def label(self):
        return STATUS.get(self.status, f"unknown status {self.status}")


class Damiao:
    """Motor coordinates in rad, rad/s, N·m. Enabling is always explicit."""

    def __init__(self, bus, profile):
        self.bus, self.profile = bus, profile

    def enable(self):
        self.bus.send(Frame(self.profile.motor_id, ENABLE))

    def disable(self):
        self.bus.send(Frame(self.profile.motor_id, DISABLE))

    def command(self, position, velocity, kp, kd, torque):
        data = _encode(self.profile.layout, (position, velocity, kp, kd, torque))
        if data[:7] == b"\xff" * 7:
            raise ValueError("reserved MIT control prefix")
        self.bus.send(Frame(self.profile.motor_id, data))

    def read(self, timeout=0.5):
        end = deadline(timeout)
        p = self.profile
        while (left := end - monotonic()) > 0:
            frame = self.bus.recv(left)
            if frame.id != p.feedback_id:
                continue
            data = frame.data
            if len(data) != 8:
                raise ValueError("bad DM4310 feedback length")
            if data[0] & 15 != p.motor_id:
                continue
            return decode_feedback(p, frame)
        raise TimeoutError("no matching motor feedback")


def decode_feedback(profile, frame):
    data = frame.data
    if (
        frame.id != profile.feedback_id
        or len(data) != 8
        or data[0] & 15 != profile.motor_id
    ):
        raise ValueError(f"invalid feedback for {profile.joint}")
    return Feedback(
        data[0] >> 4, *_decode(profile.feedback_layout, data[1:6]), *data[6:]
    )
