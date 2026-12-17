"""Source-tree bootstrap for repository-local shared Python packages."""

from __future__ import annotations

from pathlib import Path
import sys


def add_shared_packages() -> None:
    repository = Path(__file__).resolve().parents[1]
    for directory in (repository, repository / "WIT_core"):
        value = str(directory)
        if value not in sys.path:
            sys.path.insert(0, value)
