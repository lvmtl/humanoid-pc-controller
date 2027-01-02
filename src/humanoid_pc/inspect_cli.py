"""Command-line and Markdown output for model inspection."""

import json
from pathlib import Path

from .inspection import inspect_model


def register(commands):
    parser = commands.add_parser(
        "inspect", help="Diagnose a URDF, MJCF or walking profile"
    )
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument(
        "model", nargs="?", help="op3, berkeley-lite or a URDF/MJCF file"
    )
    inputs.add_argument("--profile", type=Path, help="Existing walking YAML")
    parser.add_argument(
        "--feet", nargs=2, metavar=("LEFT", "RIGHT"), help="Override foot body names"
    )
    parser.add_argument(
        "--backend", choices=("mujoco", "virtual_can"), default="mujoco"
    )
    parser.add_argument(
        "--support", action="store_true", help="Test balance with a lateral push"
    )
    parser.add_argument(
        "--auto",
        action="store_true",
        help="Select or infer a profile, test support and walking, then save only on success",
    )
    parser.add_argument("--walk", action="store_true", help="Run the four-step trial")
    parser.add_argument(
        "--write-profile",
        type=Path,
        help="Write a new YAML file without replacing an existing profile",
    )
    parser.add_argument(
        "--out", type=Path, default=Path("runs/inspect"), help="Report directory"
    )


def render(report):
    verdict = "PASS" if report["passed"] else "FAIL"
    lines = [f"Model inspection | {report['backend']} | {verdict}", ""]
    for row in report["checks"]:
        lines.append(f"[{row['status']}] {row['code']}  {row['message']}")
        if row["fix"]:
            lines.append(f"  Fix: {row['fix']}")
    return "\n".join(lines)


def execute(args):
    options = vars(args).copy()
    del options["cmd"]
    result = inspect_model(**options)
    args.out.mkdir(parents=True, exist_ok=True)
    summary = render(result)
    (args.out / "report.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    markdown = [
        "# Model inspection",
        "",
        *("    " + line for line in summary.splitlines()),
    ]
    if result.get("leg_chains"):
        markdown.extend(["", "## Leg chains", ""])
        for foot, joints in result["leg_chains"].items():
            markdown.append(f"    {foot}  " + " -> ".join(joints))
    (args.out / "report.md").write_text("\n".join(markdown) + "\n", encoding="utf-8")
    print(summary)
    print(f"\nReports in {args.out} (report.md and report.json)")
    return 0 if result["passed"] else 1
