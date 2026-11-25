"""Build arm_planner_native via setuptools + pybind11 (run under VS x64 env)."""
from __future__ import annotations

from pathlib import Path

from pybind11.setup_helpers import Pybind11Extension, build_ext
from setuptools import setup

ROOT = Path(__file__).resolve().parent

ext = Pybind11Extension(
    "arm_planner_native",
    [
        str(ROOT / "src" / "module.cpp"),
        str(ROOT / "src" / "robot.cpp"),
        str(ROOT / "src" / "collision.cpp"),
        str(ROOT / "src" / "bi_rrt.cpp"),
    ],
    include_dirs=[str(ROOT / "include")],
    cxx_std=17,
)

setup(
    name="arm-planner-native",
    version="0.1.0",
    description="Native C++ backend for arm-planner",
    ext_modules=[ext],
    cmdclass={"build_ext": build_ext},
    zip_safe=False,
)
