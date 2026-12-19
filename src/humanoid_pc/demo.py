from math import pi, sin


def march(t):
    """Two-second periodic suspended gait, starting and ending at neutral."""
    targets = {}
    for side, sign in (("left", 1), ("right", -1)):
        phase = sign * sin(pi * t)
        lift = max(0, phase) ** 2
        for name, value in zip(
            ("shoulder", "elbow", "wrist", "hip", "knee", "ankle"),
            (
                0.56 * phase,
                -0.78 * max(0, -phase) ** 2,
                0.21 * phase,
                -0.75 * lift,
                1.06 * lift,
                -0.31 * lift,
            ),
            strict=True,
        ):
            targets[f"{side}_{name}"] = value
    return targets
