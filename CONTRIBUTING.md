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
