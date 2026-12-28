# Contributing

From a fresh virtual environment in the repository root, run

```sh
python -m pip install -e '.[dev]'
ruff check src tests examples setup.py
ruff format --check src tests examples setup.py
python -m pytest -q
python -m build
```

Repeat the editable install after C++ changes. To regenerate the preview on a desktop, install Pillow and run `python examples/render.py` from the repository root.

Report bugs with OS, Python and MuJoCo versions, exact command, config and smallest reproducer. Include units and a headless regression test with controller changes. Keep physical hardware access out of default tests. Only contribute models you can distribute under the project license.

## Changes to walking control

Run the [walk-v1 experiment](docs/robustness.md) before and after a change with the same MuJoCo version and filters. Include the comparison report and explain any regression or deliberate profile change. Keep the reference manifest fixed when evaluating a candidate. Protocol changes need a new identifier, reference measurements and documented thresholds.
