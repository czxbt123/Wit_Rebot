"""Classify object-dictionary writes before any transport is opened."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from functools import lru_cache
from importlib.resources import files

import yaml


@dataclass(frozen=True)
class ObjectWritePolicy:
    name: str
    generic_write_allowed: bool
    requires_disabled: bool
    requires_exclusive_maintenance: bool = False
    requires_restart: bool = False

    def as_dict(self) -> dict:
        return asdict(self)


@lru_cache(maxsize=1)
def _rules() -> dict:
    path = files("wit_core.resources").joinpath("wit_object_safety.yaml")
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _matches(key: str, patterns: list[str]) -> bool:
    index, _, subindex = key.upper().partition(":")
    for pattern in patterns:
        expected_index, _, expected_subindex = pattern.upper().partition(":")
        if index == expected_index and expected_subindex in {"*", subindex}:
            return True
    return False


def classify_object_write(key: str, access: str) -> ObjectWritePolicy:
    """Return a default-deny policy for one dictionary object."""
    normalized = str(key).upper()
    if "W" not in str(access).upper():
        return ObjectWritePolicy("read_only", False, False)

    rules = _rules()
    if _matches(normalized, rules.get("destructive", [])):
        return ObjectWritePolicy("dedicated_command", False, True, True, True)
    if _matches(normalized, rules.get("runtime_owned", [])):
        return ObjectWritePolicy("runtime_owned", False, True, True, False)
    if _matches(normalized, rules.get("communication_disabled", [])):
        return ObjectWritePolicy(
            "communication_disabled", True, True, True, True
        )
    return ObjectWritePolicy(
        str(rules.get("default_writable_policy", "disabled_only")),
        True,
        True,
        False,
        False,
    )
