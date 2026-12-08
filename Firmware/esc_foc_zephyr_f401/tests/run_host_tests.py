"""Host C99 TDD & 3-phase PMSM SIL test runner for ESC FOC v3.0 firmware core."""
from __future__ import annotations

from datetime import date
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "core"
TESTS = ROOT / "tests"

SUITES = [
    ("test_esc_foc_math", ["test_esc_foc_math.c", "esc_foc_math.c"]),
    ("test_esc_foc_observer", ["test_esc_foc_observer.c", "esc_foc_observer.c", "esc_foc_smo.c", "esc_foc_math.c"]),
    ("test_esc_scope_nvm", ["test_esc_scope_nvm.c", "esc_foc_scope.c", "esc_nvm.c", "esc_foc_math.c"]),
    (
        "test_esc_foc_ctrl",
        ["test_esc_foc_ctrl.c", "esc_foc_ctrl.c", "esc_chime.c", "esc_foc_observer.c", "esc_foc_smo.c", "esc_foc_math.c", "esc_sensors_math.c"],
    ),
    (
        "test_esc_foc_safety_proto",
        [
            "test_esc_foc_safety_proto.c",
            "esc_protocol.c",
            "esc_safety.c",
            "esc_foc_ctrl.c",
            "esc_chime.c",
            "esc_foc_observer.c",
            "esc_foc_smo.c",
            "esc_foc_scope.c",
            "esc_nvm.c",
            "esc_foc_math.c",
            "esc_sensors_math.c",
        ],
    ),
]


def find_gcc() -> str:
    for cand in (
        shutil.which("gcc"),
        r"C:\msys64\ucrt64\bin\gcc.exe",
        r"C:\msys64\mingw64\bin\gcc.exe",
    ):
        if cand and Path(cand).is_file():
            return str(cand)
    raise RuntimeError("Host C99 gcc not found.")


def main() -> int:
    gcc = find_gcc()
    today = date.today().isoformat()
    tmp_root = Path(rf"D:\Antigravity\{today}\tmp")
    stage = tmp_root / "esc_foc_host_tests"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True, exist_ok=True)

    for folder in (CORE, TESTS):
        for f in folder.rglob("*.[ch]"):
            shutil.copy2(f, stage / f.name)

    try:
        for name, srcs in SUITES:
            exe = stage / f"{name}.exe"
            cmd = [
                gcc,
                "-std=c99",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I",
                str(stage),
                *[str(stage / s) for s in srcs],
                "-lm",
                "-o",
                str(exe),
            ]
            cp = subprocess.run(cmd, capture_output=True, text=True)
            if cp.returncode != 0:
                print(f"[BUILD FAIL] {name}:\n{cp.stdout}\n{cp.stderr}")
                return 1
            run = subprocess.run([str(exe)], capture_output=True, text=True)
            if run.stdout.strip():
                print(run.stdout.strip())
            if run.returncode != 0:
                print(f"[TEST FAIL] {name} (exit={run.returncode}):\n{run.stderr}")
                return 1
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
