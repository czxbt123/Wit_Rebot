"""Read the Web-owned Demo catalog used by the Web launcher."""

from __future__ import annotations

from pathlib import Path

import yaml


WEB_ACTIONS = {"state", "firmware", "gravity"}
GRAVITY_MODES = {"free", "damped", "velocity_lock"}


def demo_catalog(repository: Path) -> list[dict]:
    path = repository / "WIT_web/config/demos.yaml"
    payload = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if payload.get("schema_version") != 1 or not isinstance(payload.get("demos"), list):
        raise RuntimeError(f"{path} 的 Demo 清单格式无效")
    result = []
    seen = set()
    for item in payload["demos"]:
        if not isinstance(item, dict):
            raise RuntimeError(f"{path} 的 Demo 条目必须是映射")
        demo_id = str(item.get("id", ""))
        command = str(item.get("command", ""))
        if not demo_id or demo_id in seen or not command or "\n" in command:
            raise RuntimeError(f"{path} 包含无效或重复的 Demo：{demo_id!r}")
        seen.add(demo_id)
        action = str(item.get("web_action", ""))
        if action not in WEB_ACTIONS:
            raise RuntimeError(f"{path} 的 Demo 动作无效：{action!r}")
        gravity_mode = item.get("gravity_mode")
        if action == "gravity" and gravity_mode not in GRAVITY_MODES:
            raise RuntimeError(f"{path} 的重力补偿模式无效：{gravity_mode!r}")
        result.append({
            "id": demo_id,
            "name_zh": str(item.get("name_zh", demo_id)),
            "name_en": str(item.get("name_en", demo_id)),
            "command": command,
            "motion": bool(item.get("motion", False)),
            "web_action": action,
            "web_runnable": True,
            "gravity_mode": gravity_mode,
        })
    return result
