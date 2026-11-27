"""WIT MuJoCo 本机桥接协议的稳定字段定义。"""

from __future__ import annotations

from typing import Any


PROTOCOL_NAME = "WIT_MUJOCO/1"
SCHEMA_VERSION = 1


def require_schema(payload: dict[str, Any]) -> None:
    """拒绝未知协议版本，避免错误产品被静默驱动。"""
    version = payload.get("schema_version", SCHEMA_VERSION)
    if version != SCHEMA_VERSION:
        raise ValueError(
            f"不支持的 MuJoCo 桥接协议版本 {version!r}；当前版本为 {SCHEMA_VERSION}"
        )


def require_product(payload: dict[str, Any], product_id: str) -> None:
    """存在 product_id 时必须与已加载模型一致。"""
    requested = payload.get("product_id")
    if requested is not None and requested != product_id:
        raise ValueError(
            f"桥接请求产品 {requested!r} 与当前 MuJoCo 产品 {product_id!r} 不一致"
        )
