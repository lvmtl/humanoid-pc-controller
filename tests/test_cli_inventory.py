"""Keep the v1.6 public commands discoverable during refactoring."""

import sys

import pytest

from humanoid_pc.__main__ import main

COMMANDS = [
    "can",
    "teleop",
    "navigate",
    "models",
    "benchmark",
    "topology",
    "topology-benchmark",
    "inspect",
    "sweep",
    "compare-runs",
    "portable-walk",
    "studio",
    "import",
    "optimize",
    "validate",
    "visualize",
    "omni",
    "walk",
    "gait",
    "stand",
    "compare",
    "doctor",
    "demo",
]


@pytest.mark.parametrize("command", COMMANDS)
def test_command_help(command, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["hpc", command, "--help"])
    with pytest.raises(SystemExit) as exit_info:
        main()
    assert exit_info.value.code == 0
    assert f"hpc {command} " in capsys.readouterr().out
