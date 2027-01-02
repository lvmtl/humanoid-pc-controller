"""Run independent walking sessions on a shared simulation clock."""

import csv
import hashlib
import json
from contextlib import ExitStack
from pathlib import Path

import numpy as np

from .. import portable_walk as walk
from ..sweep import prepare
from .geometry import geometry, overlays


def save(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, allow_nan=False, separators=(",", ":"))


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def report(data, path):
    template = Path(__file__).with_name("studio.html").read_text()
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    with path.open("x", encoding="utf-8") as stream:
        stream.write(template.replace("/*EXPERIMENT*/", payload))


class Trial:
    def __init__(self, walker, folder, profile, stack):
        self.walker = walker
        robot = walker.robot
        self.folder = folder
        folder.mkdir()
        self.trace = stack.enter_context((folder / "trace.csv").open("x", newline=""))
        self.writer = csv.writer(self.trace)
        self.writer.writerow([*walk.TRACE_FIELDS, "kp", "kd", "push_y_N", *robot.names])
        self.rows = []
        self.shapes = geometry(robot)
        extent = max(
            robot.data.geom_xpos[shape["id"], 2]
            + np.max(
                np.asarray(shape["points"]) @ robot.data.geom_xmat[shape["id"], 6:9]
            )
            for shape in self.shapes
        )
        self.data = {
            "extent": float(max(extent, walker.height)),
            "profile": Path(profile).name,
            "model": robot.path.name,
            "joints": list(robot.names),
            "limits": robot.limits.tolist(),
            "shapes": self.shapes,
            "frames": [],
            "height": float(walker.height),
            "weight": float(walker.weight),
            "kp": walker.kp,
            "kd": walker.kd,
            "source_sha256": robot.metadata()["source_sha256"],
        }
        self.done = False

    def step(self, tick, force):
        walker = self.walker
        robot = walker.robot
        robot.data.xfrc_applied[1, 1] = force
        _, torque = walker.step(tick)
        row = walk.observe(walker)
        if not np.isfinite(row).all() or not np.isfinite(torque).all():
            raise ValueError("Non-finite studio sample")
        self.writer.writerow([*row, walker.kp, walker.kd, force, *torque])
        self.rows.append(row)
        self.done = (
            walk.stop_for_tilt(row[10]) or tick + 1 == 3500 + 2250 * walker.steps
        )
        if tick % 10 == 0 or self.done:
            self.data["frames"].append(
                {
                    "time": row[0],
                    "tilt": row[10],
                    "loads": row[7:9],
                    "torque": torque.tolist(),
                    "push": force,
                    **overlays(robot, self.shapes),
                }
            )

    def finish(self):
        self.trace.flush()
        walker = self.walker
        result = walk.evaluate(self.rows, walker.weight, walker.height, walker.steps)
        result.update(
            samples=len(self.rows), trace_sha256=digest(self.folder / "trace.csv")
        )
        self.data["result"] = result
        save(self.folder / "summary.json", result)


def run(profiles, out, *, steps=4, backend="mujoco", live=None, controllers=None):
    walk.validate_steps(steps)
    if isinstance(profiles, (str, Path)):
        profiles = [profiles]
    if not 1 <= len(profiles) <= 4:
        raise ValueError("Choose one to four profiles")
    if controllers is None:
        controllers = ["baseline"] * len(profiles)
    if len(controllers) != len(profiles) or any(
        name not in ("baseline", "adaptive", "dynamic") for name in controllers
    ):
        raise ValueError("Choose one supported controller per profile")
    inputs = [walk.load_profile(name) for name in profiles]
    root = prepare(out)
    with ExitStack() as stack:
        trials = []
        for index, ((source, config), profile) in enumerate(
            zip(inputs, profiles, strict=True)
        ):
            walker = stack.enter_context(
                walk.walking_session(
                    source, config, backend, steps=steps, controller=controllers[index]
                )
            )
            trials.append(Trial(walker, root / str(index), profile, stack))
            trials[-1].data["controller"] = controllers[index]
        data = {
            "version": 1,
            "steps": steps,
            "backend": backend,
            "trials": [t.data for t in trials],
        }
        if live:
            live.start(data)
        for tick in range(3500 + 2250 * steps):
            for index, trial in enumerate(trials):
                if not trial.done:
                    force = live.control(index, trial.walker, tick) if live else 0.0
                    trial.step(tick, force)
            if live and tick % 10 == 0:
                live.publish(data)
            if all(t.done for t in trials):
                break
        for trial in trials:
            trial.finish()
        if live:
            live.publish(data)
        save(root / "experiment.json", data)
        report(data, root / "studio.html")
        save(
            root / "manifest.json",
            {"experiment_sha256": digest(root / "experiment.json")},
        )
    return all(t.data["result"]["passed"] for t in trials)


def replay(root, out):
    root = Path(root)
    manifest = json.loads((root / "manifest.json").read_text())
    if digest(root / "experiment.json") != manifest["experiment_sha256"]:
        raise ValueError("Experiment digest mismatch")
    data = json.loads((root / "experiment.json").read_text())
    if data["version"] != 1 or not 1 <= len(data["trials"]) <= 4:
        raise ValueError("Unsupported experiment")
    for index, trial in enumerate(data["trials"]):
        if digest(root / str(index) / "trace.csv") != trial["result"]["trace_sha256"]:
            raise ValueError("Trace digest mismatch")
    report(data, Path(out))
