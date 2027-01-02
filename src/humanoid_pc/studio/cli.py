"""Command line integration for the studio."""

from pathlib import Path

from . import experiment


def register(commands):
    studio = commands.add_parser(
        "studio", help="Record synchronized 3D walking experiments"
    )
    studio.add_argument("profiles", nargs="+")
    studio.add_argument("--out", type=Path, required=True)
    studio.add_argument(
        "--controller",
        choices=("baseline", "adaptive", "dynamic"),
        action="append",
        help="Repeat once per profile to compare controllers",
    )
    studio.add_argument("--steps", type=int, default=4)
    studio.add_argument(
        "--backend", choices=("mujoco", "virtual_can"), default="mujoco"
    )
    studio.add_argument(
        "--live", action="store_true", help="Serve an interactive session on loopback"
    )
    view = commands.add_parser(
        "visualize", help="Verify an experiment and rebuild its offline report"
    )
    view.add_argument("experiment", type=Path)
    view.add_argument("--out", type=Path, required=True)
    view.add_argument("--fps", type=int, default=10)
    view.add_argument("--speed", type=float, default=1.0)
    view.add_argument(
        "--browser", help="Path to a Chromium executable for video export"
    )


def execute(args):
    if args.cmd == "visualize":
        if args.out.suffix in (".mp4", ".gif"):
            from .export import export

            export(
                args.experiment,
                args.out,
                fps=args.fps,
                speed=args.speed,
                browser=args.browser,
            )
        else:
            experiment.replay(args.experiment, args.out)
        print(args.out)
        return 0
    options = {
        "steps": args.steps,
        "backend": args.backend,
        "controllers": args.controller,
    }
    if args.live:
        from .live import Live

        with Live() as live:
            passed = experiment.run(args.profiles, args.out, live=live, **options)
    else:
        passed = experiment.run(args.profiles, args.out, **options)
    print(args.out / "studio.html")
    return int(not passed)
