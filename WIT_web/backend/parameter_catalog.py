"""WTZN 参数中心使用的 WIT 私有对象目录。"""

from __future__ import annotations

import json
from importlib.resources import files

from _monorepo import add_shared_packages

add_shared_packages()

from wit_core.safety import classify_object_write


TYPE_CODES = {
    "Uint8": "u8",
    "Int8": "i8",
    "Uint16": "u16",
    "Int16": "i16",
    "Uint32": "u32",
    "Int32": "i32",
    "Float32": "f32",
}


def _load_wit_parameters() -> list[dict]:
    """从 WIT_core 的唯一字典生成后端目录和写入安全策略。"""
    path = files("wit_core.resources").joinpath("wit_object_dictionary.json")
    source = json.loads(path.read_text(encoding="utf-8"))
    parameters: list[dict] = []
    for item in source:
        policy = classify_object_write(item["key"], item["access"])
        parameters.append(
            {
                "key": item["key"],
                "index": int(item["index"]),
                "subindex": int(item["subindex"]),
                "name": item["name"],
                "type": TYPE_CODES[item["type"]],
                "writable": "W" in item["access"],
                "access": item["access"],
                "pdo": bool(item["pdo"]),
                "storable": bool(item["storable"]),
                "unit": "",
                "write_policy": policy.name,
                "generic_write_allowed": policy.generic_write_allowed,
                "requires_disabled": policy.requires_disabled,
                "requires_exclusive_maintenance": policy.requires_exclusive_maintenance,
                "requires_restart": policy.requires_restart,
            }
        )
    return parameters


WIT_PARAMETERS = _load_wit_parameters()


