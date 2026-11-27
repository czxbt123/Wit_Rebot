"""与上层客户端无关的本机 MuJoCo 通信协议。"""

from .protocol import PROTOCOL_NAME, SCHEMA_VERSION

__all__ = ["PROTOCOL_NAME", "SCHEMA_VERSION"]
