"""Finch sagittal leg geometry. Coordinates relative to hip, x forward, z up."""

from math import acos, atan2, cos, isfinite, sin

L = 0.30
LIMITS = ((-1.6, 1.0), (-0.1, 2.0), (-0.9, 0.9))


def leg_fk(hip, knee, ankle):
    """Return ankle pivot x, z and foot pitch relative to the torso."""
    if not all(map(isfinite, (hip, knee, ankle))):
        raise ValueError("nonfinite angle")
    return (
        -L * (sin(hip) + sin(hip + knee)),
        -L * (cos(hip) + cos(hip + knee)),
        hip + knee + ankle,
    )


def leg_ik(x, z, pitch=0.0):
    """Flexed-knee branch. Reject unreachable targets and joint limit violations."""
    if not all(map(isfinite, (x, z, pitch))):
        raise ValueError("nonfinite target")
    length = (x * x + z * z) ** 0.5
    if not 0 < length <= 2 * L + 1e-12:
        raise ValueError("unreachable ankle")
    knee = 2 * acos(min(1.0, length / (2 * L)))
    hip = atan2(-x, -z) - knee / 2
    angles = (hip, knee, pitch - hip - knee)
    if any(not lo - 1e-10 <= q <= hi + 1e-10 for q, (lo, hi) in zip(angles, LIMITS)):
        raise ValueError("outside Finch joint limits")
    return angles
