import sys
from importlib.util import find_spec
from pathlib import Path

from pybind11.setup_helpers import Pybind11Extension
from setuptools import setup

extensions = [Pybind11Extension("humanoid_pc._core", ["cpp/core.cpp"], cxx_std=17)]
spec = find_spec("mujoco")
if sys.platform in ("linux", "darwin") and spec:
    headers = Path(spec.origin).parent / "include"
    if (headers / "mujoco/mujoco.h").is_file():
        extensions.append(
            Pybind11Extension(
                "humanoid_pc._fast",
                ["cpp/fast.cpp"],
                cxx_std=17,
                include_dirs=[str(headers)],
                extra_compile_args=["-ffp-contract=off"],
                libraries=["dl"] if sys.platform == "linux" else [],
            )
        )
setup(ext_modules=extensions)
