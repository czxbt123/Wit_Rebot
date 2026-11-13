"""Small, inspectable JSON manifests for calibration observations."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def load_manifest(path: str | Path, expected_kind: str | None = None) -> dict:
    target = Path(path)
    if not target.is_file():
        raise FileNotFoundError(target)
    data = json.loads(target.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or not isinstance(data.get("samples"), list):
        raise ValueError(f"invalid calibration manifest: {target}")
    if expected_kind is not None and data.get("kind") != expected_kind:
        raise ValueError(
            f"manifest kind is {data.get('kind')!r}, expected {expected_kind!r}"
        )
    return data


def create_manifest(kind: str, metadata: dict[str, Any] | None = None) -> dict:
    return {
        "schema_version": 1,
        "kind": kind,
        "metadata": metadata or {},
        "samples": [],
    }


def write_manifest(path: str | Path, data: dict) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".tmp")
    temporary.write_text(
        json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    temporary.replace(target)


def append_sample(path: str | Path, kind: str, sample: dict, metadata: dict | None = None) -> dict:
    target = Path(path)
    data = (
        load_manifest(target, kind)
        if target.exists()
        else create_manifest(kind, metadata)
    )
    data["samples"].append(sample)
    write_manifest(target, data)
    return data
