"""Locate a prepared project Python when a demo misses an optional package."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
from typing import NoReturn


def _candidate_pythons(project_root: Path) -> list[Path]:
    configured = os.environ.get("WIT_REBOT_PYTHON", "").strip()
    candidates = [
        Path(configured) if configured else Path(),
        project_root / "WIT_web/.venv/bin/python",
        project_root / "WIT_web/.venv/Scripts/python.exe",
        project_root.parent / "miniforge3/envs/wit-rebot/bin/python",
        project_root / "miniforge3/envs/wit-rebot/bin/python",
    ]
    result: list[Path] = []
    for candidate in candidates:
        if not str(candidate) or candidate in result:
            continue
        result.append(candidate)
    return result


def reexec_with_project_python(
    project_root: Path,
    script: Path,
    argv: list[str],
    required_module: str,
) -> NoReturn:
    """Re-run a demo with a prepared Web/Conda Python containing a module.

    Fresh tutorial installations create ``WIT_web/.venv`` while older local
    installations often use a sibling ``miniforge3/envs/wit-rebot``.  Demo
    entry points accept both layouts instead of assuming Miniforge lives in
    the repository.
    """
    current = Path(sys.executable).resolve()
    for candidate in _candidate_pythons(project_root):
        if not candidate.is_file() or candidate.resolve() == current:
            continue
        check = subprocess.run(
            [str(candidate), "-c", f"import {required_module}"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        if check.returncode == 0:
            os.execv(
                str(candidate),
                [str(candidate), str(script), *argv],
            )
    raise RuntimeError(
        f"当前 Python 缺少 {required_module}；请先运行 "
        "WIT_web/Wit_Rebot_setup_ubuntu.sh"
    )
