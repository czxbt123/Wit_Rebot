"""Source-tree bootstrap for repository-local shared Python packages."""

from __future__ import annotations

from pathlib import Path
import sys


def add_shared_packages() -> None:
    core_project = Path(__file__).resolve().parents[1] / "WIT_core"
    if core_project.is_dir():
        value = str(core_project)
        if value not in sys.path:
            sys.path.insert(0, value)
