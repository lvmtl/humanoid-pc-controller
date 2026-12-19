"""Run one named-joint policy under either backend on a paced worker."""

import argparse
import json

from humanoid_pc import Robot
from humanoid_pc.demo import march


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--backend", choices=["virtual_can", "mujoco"], default="virtual_can"
    )
    args = parser.parse_args()
    with Robot(backend=args.backend) as robot:
        timing = robot.run_periodic(
            lambda state: march(state.time + robot.dt), 2 * robot.frequency
        )
        print(json.dumps(timing, indent=2))
        print("Final left knee (rad)", robot.get_state().position["left_knee"])
    if robot.manager:
        print(json.dumps(robot.manager.diagnostics(), indent=2))


if __name__ == "__main__":
    main()
