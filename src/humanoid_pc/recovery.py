"""Simulation-only support gating with an explicit wall-clock deadline."""

import csv
import hashlib
import itertools
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from . import portable_walk as walk
from . import walk_suite as suite
from .adaptive import AdaptiveWalker
from .dynamic import DynamicWalker, VariableDelay
from .prediction import PredictiveWalker
from .topology import TopologyRobot
from .virtual_can import FeedbackRangeError

DT = suite.DT
DEADLINE = suite.TICKS
PULSE = 50
FIRST_SWING = 2050
STRIDE_TICKS = 2250
BUDGET = 125
SUPPORT = 0.8
FIELDS = walk.TRACE_FIELDS + [
    "left_slip_m_s",
    "right_slip_m_s",
    "plan_tick",
    "waiting",
    "push_y_n",
    "clipped_joints",
    "command_norm_nm",
    "dispatched_norm_nm",
]


@dataclass(frozen=True)
class Scenario:
    seed: int
    tick: int
    push_bw: float
    friction: float
    delay_ticks: int

    def __post_init__(self):
        if type(self.tick) is not int or not 500 <= self.tick < 5000:
            raise ValueError("Disturb the first or second step")
        if not 0 < abs(self.push_bw) <= 0.1 or not 0.4 <= self.friction <= 1.5:
            raise ValueError("Invalid push or friction")
        if type(self.delay_ticks) is not int or self.delay_ticks not in (0, 1, 3):
            raise ValueError("Expected 0, 1 or 3 delay ticks")

    @property
    def step(self):
        return (self.tick - 500) // 2250 + 1

    def describe(self):
        offset = (self.tick - 500) % 2250
        phase = "transfer" if offset < 1550 else "lift" if offset < 1900 else "lower"
        return {
            **asdict(self),
            "side": "left" if self.push_bw > 0 else "right",
            "step": self.step,
            "phase": phase,
            "time_s": self.tick * DT,
            "duration_s": PULSE * DT,
            "delay_s": self.delay_ticks * DT,
        }


class SupportGate:
    """Hold the last pre-lift pose until the opposite foot can support the swing."""

    def __init__(self, enabled, steps=4):
        self.enabled = enabled
        self.swings = range(
            FIRST_SWING, FIRST_SWING + STRIDE_TICKS * steps, STRIDE_TICKS
        )
        self.clock = 0
        self.waited = 0
        self.events = []
        self.waiting = False

    def next_tick(self, tick, loads, weight):
        if self.enabled and self.clock in self.swings:
            stance = 1 - self.swings.index(self.clock) % 2
            fraction = loads[stance] / weight
            if fraction < SUPPORT:
                if not self.waiting:
                    self.events.append(
                        {
                            "action": "pause",
                            "tick": tick,
                            "stance": stance,
                            "load_bw": float(fraction),
                        }
                    )
                self.waiting = True
                if self.waited == BUDGET:
                    self.events.append(
                        {
                            "action": "stop",
                            "tick": tick,
                            "stance": stance,
                            "load_bw": float(fraction),
                        }
                    )
                    return None
                self.waited += 1
                return self.clock - 1
            if self.waiting:
                self.events.append(
                    {
                        "action": "resume",
                        "tick": tick,
                        "stance": stance,
                        "load_bw": float(fraction),
                    }
                )
                self.waiting = False
        self.clock += 1
        return self.clock - 1


def measure(walker, scenario, gate, rows, *, channel=None):
    robot = walker.robot
    delay = (
        channel
        if channel is not None
        else suite.TorqueDelay(
            scenario.delay_ticks if scenario else 0, len(robot.names)
        )
    )
    loads = (0.0, 0.0)
    for tick in range(3500 + STRIDE_TICKS * walker.steps):
        plan = gate.next_tick(tick, loads, walker.weight)
        if plan is None:
            return "support_timeout"
        force = (
            scenario.push_bw * walker.weight
            if scenario and scenario.tick <= tick < scenario.tick + PULSE
            else 0.0
        )
        robot.data.xfrc_applied[1, 1] = force
        raw = walker.command(plan)
        clipped = np.clip(raw, -robot.limits, robot.limits)
        if channel is not None:
            estimate = getattr(walker, "estimator", None)
            channel.estimates.append(
                (estimate.delay_ms, estimate.confidence)
                if isinstance(walker, DynamicWalker)
                else (2 * estimate.delay, 0.0)
            )
        sent = delay.dispatch(clipped)
        trip = None
        try:
            walker.apply(sent)
        except FeedbackRangeError as error:
            trip = str(error)
        row = walk.observe(walker, include_slip=True)
        loads = row[7:9]
        row.extend(
            [
                plan,
                int(gate.waiting),
                force,
                np.count_nonzero(raw != clipped),
                np.linalg.norm(clipped),
                np.linalg.norm(sent),
            ]
        )
        if not np.isfinite(row).all():
            raise ValueError("Non-finite recovery measurement")
        rows.append(row)
        if trip:
            return trip
        if walk.stop_for_tilt(row[10]):
            return "tilt"
    return None


def summarize(rows, scenario, weight, height, joints, stop):
    data = np.asarray(rows)
    result = walk.evaluate(data[:, :12], weight, height)
    events = result["steps"]
    # The next two planned swings follow the disturbed step, even if it was missed.
    next_two = []
    for index in (scenario.step, scenario.step + 1):
        begin = (FIRST_SWING + STRIDE_TICKS * index) - 250
        end = (FIRST_SWING + STRIDE_TICKS * index) + 700
        matches = [
            t
            for t, side, _ in events
            if side == index % 2 and begin <= data[round(t / DT) - 1, 14] < end
        ]
        next_two.append(len(matches) == 1)
    after = [(t, side) for t, side, _ in events if t >= (scenario.tick + PULSE) * DT]
    regained = next((t for (_, a), (t, b) in itertools.pairwise(after) if a != b), None)
    support = data[:, 7:9] >= weight * 0.2
    slip = float((data[:, 12:14] * support).sum() * DT)
    passed = result["passed"] and stop is None
    recovered = passed and all(next_two) and regained is not None
    return {
        **result,
        "passed": passed,
        "recovered": recovered,
        "stop_reason": stop,
        "status": "CONTROLLED_STOP"
        if stop == "support_timeout"
        else "STOPPED"
        if stop
        else "PASS"
        if passed
        else "FAIL",
        "samples": len(data),
        "duration_s": len(data) * DT,
        "push_ticks": int(np.count_nonzero(data[:, 16])),
        "next_two_steps": next_two,
        "final_hold": result["checks"]["complete"] and result["checks"]["stopped"],
        "recovery_s": round(regained - scenario.tick * DT, 6)
        if regained is not None
        else None,
        "corrective_steps": 0,
        "lateral_drift_m": float(data[-1, 2] - data[0, 2]),
        "foot_slip_m": slip,
        "saturation_fraction": float(data[:, 17].sum() / (len(data) * joints)),
    }


def trial(
    profile,
    backend,
    scenario,
    enabled,
    out,
    *,
    steps=4,
    predict=False,
    adaptive=False,
    dynamic=False,
    latency_ms=None,
):
    walk.validate_steps(steps)
    if scenario is not None and steps != 4:
        raise ValueError("recovery-v1 requires four steps")
    if dynamic and (predict or adaptive or enabled):
        raise ValueError("Select one recovery controller")
    channel = None
    if latency_ms is not None:
        if (
            not (dynamic or adaptive)
            or predict
            or enabled
            or scenario is None
            or scenario.delay_ticks
        ):
            raise ValueError(
                "Variable latency requires an adaptive or dynamic trial with zero fixed delay"
            )
        channel = VariableDelay(latency_ms, DEADLINE)
    source, config = walk.load_profile(profile)
    folder = Path(out)
    folder.mkdir(parents=True, exist_ok=False)
    rows = []
    gate = SupportGate(enabled, steps)
    with TopologyRobot(
        source,
        backend=backend,
        feet=config["feet"],
        torque_limit=config.get("torque_limit", 5.0),
    ) as robot:
        gains = (config["seed"], config.get("kp", 8.0), config.get("kd", 0.35))
        if dynamic:
            walker = DynamicWalker(robot, *gains)
        elif adaptive:
            walker = AdaptiveWalker(robot, *gains)
        elif predict and scenario and scenario.delay_ticks:
            walker = PredictiveWalker(robot, *gains, scenario.delay_ticks)
        else:
            walker = walk.Walker(robot, *gains)
        walker.crouch = config.get("crouch", 0.009)
        walker.steps = steps
        # MuJoCo combines friction from both geometries. Set both contact parties.
        if scenario is not None:
            model = robot.model
            model.geom_friction[model.geom_bodyid == 0, 0] = scenario.friction
            model.geom_friction[np.isin(model.geom_bodyid, robot.foot_ids), 0] = (
                scenario.friction
            )
        try:
            if channel is None:
                stop = measure(walker, scenario, gate, rows)
            else:
                stop = measure(walker, scenario, gate, rows, channel=channel)
                channel.save(folder / "latency.npz")
        finally:
            with (folder / "trace.csv").open("x", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(FIELDS)
                writer.writerows(rows)
        if scenario:
            result = summarize(
                rows, scenario, walker.weight, walker.height, len(robot.names), stop
            )
        else:
            result = walk.evaluate(
                np.asarray(rows)[:, :12], walker.weight, walker.height, steps
            )
            result.update(
                samples=len(rows),
                stop_reason=stop,
                passed=result["passed"] and stop is None,
            )
        result.update(
            profile=config,
            backend=backend,
            scenario=scenario.describe() if scenario else None,
            controller="dynamic"
            if dynamic
            else "adaptive"
            if adaptive
            else "predictive"
            if predict
            else "gate"
            if enabled
            else "baseline",
            events=gate.events,
            waited_ticks=gate.waited,
            weight_N=walker.weight,
            height_m=walker.height,
            joint_count=len(robot.names),
            source_sha256=robot.metadata()["source_sha256"],
            trace_sha256=hashlib.sha256(
                (folder / "trace.csv").read_bytes()
            ).hexdigest(),
        )
        if channel is not None:
            result["latency_sha256"] = hashlib.sha256(
                (folder / "latency.npz").read_bytes()
            ).hexdigest()
        if adaptive or dynamic:
            result.update(
                estimated_delay=walker.estimator.delay,
                delay_changes=walker.changes,
                peak_offset_m=walker.peak_offset,
            )
    suite.write_json(folder / "summary.json", result)
    return result
