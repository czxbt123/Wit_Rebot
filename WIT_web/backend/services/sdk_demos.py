"""Read the Web-owned Demo catalog used by the Web launcher."""

from __future__ import annotations

from pathlib import Path

import yaml


WEB_ACTIONS = {"state", "gravity", "safe_home", "open_panel"}
PANEL_TARGETS = {
    "toggle-joints-panel", "toggle-tcp-control", "toggle-teaching", "toggle-vision",
}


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
        target = str(item.get("target", ""))
        if action not in WEB_ACTIONS:
            raise RuntimeError(f"{path} 的 Demo 动作无效：{action!r}")
        if action == "open_panel" and target not in PANEL_TARGETS:
            raise RuntimeError(f"{path} 的 Demo 面板目标无效：{target!r}")
        result.append({
            "id": demo_id,
            "name_zh": str(item.get("name_zh", demo_id)),
            "name_en": str(item.get("name_en", demo_id)),
            "command": command,
            "motion": bool(item.get("motion", False)),
            "web_action": action,
            "web_runnable": True,
            "target": target or None,
            "control_mode": item.get("control_mode"),
        })
    return result
