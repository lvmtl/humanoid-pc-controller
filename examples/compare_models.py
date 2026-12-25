"""Compare the same joint command on two open humanoids and two backends."""

from math import cos, pi, sqrt

from humanoid_pc.topology import MODELS, TopologyRobot


def tracking_error(model, backend):
    """Return the RMS error across all joints and samples, in milliradians."""
    with TopologyRobot(model, backend=backend) as robot:
        total = 0.0
        for tick in range(500):
            offset = 0.01 * (1 - cos(2 * pi * tick / 500))
            target = (robot.home + offset).clip(*robot.bounds.T)
            measured = robot.step(dict(zip(robot.names, target, strict=True)))
            total += ((target - measured) ** 2).mean()
        return 1000 * sqrt(total / 500)


def main():
    print("Model           Direct (mrad)   Virtual CAN (mrad)")
    for model in MODELS:
        direct = tracking_error(model, "mujoco")
        can = tracking_error(model, "virtual_can")
        print(f"{model:15} {direct:13.2f}   {can:18.2f}")


if __name__ == "__main__":
    main()
