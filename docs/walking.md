# Finch 18 · Continuous walking

![Virtual CAN rollout at four times simulation speed](walk.gif)

## Reproduce the walk

```sh
hpc walk
hpc walk --backend virtual_can
hpc walk --distance 0.4 --length 0.08 --cadence 30 --lift 0.04 --out runs/short
```

The default trial uses 17,300 physics steps of 2 ms. Use `--viewer` for a following camera on Linux. On macOS run `mjpython -m humanoid_pc walk --backend virtual_can --viewer`. Without a viewer the simulation runs as fast as the host permits.

| Option | Default | Accepted input |
| --- | ---: | --- |
| `--distance` | 1 m | 0.3–2 m |
| `--length` | 0.10 m | 0.07–0.11 m nominal advancing step |
| `--cadence` | 24 | 18–30 alternating placements per minute |
| `--lift` | 0.045 m | 0.035–0.055 m peak planned clearance |

The input bounds define a simulation experiment. Run the checks on each combination. The commanded length is an upper bound on spacing between successive leading footprints. At cruise a trailing foot swings forward about twice that length. The planner divides the distance into N = ceil(distance / length) equal increments, halves the first and last increments and adds a closing placement. For 1 m with 10 cm increments the leading positions are 5, 15, …, 95, 100 cm, then both feet finish at 100 cm. The final closing placement counts only if the trailing foot lifts, advances and lands.

Default outputs go to `runs/walk_mujoco` or `runs/walk_virtual_can`. Repeated runs replace files with the same names. Open `index.html` to play or scrub through the 50 Hz replay. The footprint view follows the base and omits small foot rotations. The CSV retains all 500 Hz world-frame samples. The JSON lists measured steps, liftoff and touchdown times, stance drift, ZMP margins and pass criteria.

## Controller

The [planner](../src/humanoid_pc/walk.py) runs a linear inverted pendulum model independently in two horizontal axes. With constant CoM height 0.67 m, the estimated zero moment point is p = x − (0.67 / 9.81) x″. A discrete triple integrator updates position, velocity and acceleration under constant jerk at 100 Hz. The Riccati iteration minimizes squared ZMP error plus 10⁻⁵ times squared jerk. The preview term uses 200 future reference samples (2 s), holding the last reference beyond the end. This generates the nominal CoM path before rollout. The controller interpolates it at 500 Hz, applies Finch's pelvis offsets, solves leg IK and uses the existing measured contact ZMP and IMU feedback to adjust joint torques.

The phases are preparation, startup, cruise, braking, closing and standing. Each step allocates 55% to load transfer and 45% to swing. Step length changes during startup and braking while cadence stays constant. After liftoff the controller waits up to 0.5 s for load to exceed 2 N before advancing. After the closing step, integrated base position error trims the pelvis target by at most ±25 mm. Load returns to equal support over 1.5 s, followed by 2.5 s of standing. Joint torques drive the motion throughout, with no base resets or external pushes.

## Acceptance criteria

- Distance uses the last two seconds' mean base X minus its initialized X of 0.034 m. Tolerance is 5 mm. Both feet must finish within 25 mm of their target X.
- The [independent report](../src/humanoid_pc/walk_report.py) requires alternating feet, sole clearance above 10 mm, swing load below 1 N and stance load above 90% of weight. Each counted swing must exceed 0.3 s and advance over 20 mm before reloading above 5 N. The stance foot must drift less than 5 mm during that interval, with at least 3 mm ZMP margin.
- No nonfoot contact is permitted. Peak tilt stays under 5°, 2D ZMP RMS tracking distance under 35 mm. The last two seconds require double support, peak tilt below 1°, peak base speed below 20 mm/s and fore-aft range below 3 mm. A failed check returns a nonzero exit code.
- No physical CAN link is opened. This uses Finch 18's [ideal gearing and flat-ground assumptions](gait.md). Timing and foot placement are preplanned. The controller has no obstacle avoidance, terrain adaptation or real-hardware validation.

```python
from humanoid_pc.walk import Walk
from humanoid_pc.standing import DT

with Walk("virtual_can", distance=1, length=.1, cadence=24, lift=.045) as robot:
    while robot.clock < round(robot.duration / DT):
        robot.step()
    print(robot.phase, robot.landed, robot.d.qpos[0] - .034)
```

Run `pytest -q tests/test_walk.py` for the preview, phase guard and both one-meter integration tests. Recreate the accelerated GIF with Pillow, OpenGL and `python examples/render_walk.py`.
