#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="${WTZN_VENV:-${PROJECT_DIR}/.venv}"
HOST="${WTZN_HOST:-127.0.0.1}"
PORT="${WTZN_PORT:-8088}"
URL="http://${HOST}:${PORT}"

log() {
    printf '[WTZN] %s\n' "$*"
}

if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
    log "未找到项目虚拟环境，开始执行首次安装……"
    "${PROJECT_DIR}/Wit_Rebot_setup_ubuntu.sh"
fi

PYTHON="${VENV_DIR}/bin/python"
if ! "${PYTHON}" -c \
    'import fastapi, uvicorn, yaml, xacro, wit_core' \
    >/dev/null 2>&1; then
    log "项目依赖不完整，开始修复……"
    "${PROJECT_DIR}/Wit_Rebot_setup_ubuntu.sh"
fi

# A Git update may change WITD RPC capabilities while leaving the existing
# Web virtual environment intact.  The build helper performs a cheap freshness
# check and rebuilds only when runtime sources or active configuration changed.
WTZN_VENV="${VENV_DIR}" WTZN_PYTHON="${PYTHON}" \
    "${PROJECT_DIR}/Wit_Rebot_build_runtime_ubuntu.sh"

cd "${PROJECT_DIR}"

if "${PYTHON}" - "${URL}/api/status" <<'PY' >/dev/null 2>&1
import json
import sys
from urllib.request import urlopen

with urlopen(sys.argv[1], timeout=0.4) as response:
    payload = json.load(response)
compatible = (
    payload.get("app_version") == "0.7.0"
    and payload.get("protocol") == "WIT_RPC/1"
    and "connected" in payload
    and "motors" in payload
)
raise SystemExit(0 if compatible else 1)
PY
then
    log "WTZN 已经在运行：${URL}"
    if [[ "${WTZN_OPEN_BROWSER:-1}" != "0" ]] && command -v xdg-open >/dev/null 2>&1; then
        xdg-open "${URL}" >/dev/null 2>&1 || true
    fi
    exit 0
fi

if "${PYTHON}" - "${HOST}" "${PORT}" <<'PY' >/dev/null 2>&1
import socket
import sys

with socket.socket() as sock:
    raise SystemExit(0 if sock.connect_ex((sys.argv[1], int(sys.argv[2]))) == 0 else 1)
PY
then
    log "端口 ${HOST}:${PORT} 已被旧版或其他 Web 进程占用。"
    log "请先在启动旧 Web 的系统终端按 Ctrl+C，再重新运行本脚本。"
    log "不要改用 8089，否则浏览器可能继续连接旧版后端。"
    exit 1
fi

log "启动 WTZN Motion Studio：${URL}"
log "Web 不再访问串口；默认连接本机唯一的 witd（127.0.0.1:8765）。"
log "关闭服务请在本终端按 Ctrl+C。"

if [[ "${WTZN_OPEN_BROWSER:-1}" != "0" ]] \
    && command -v xdg-open >/dev/null 2>&1 \
    && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    (
        sleep 1
        xdg-open "${URL}" >/dev/null 2>&1 || true
    ) &
fi

exec "${PYTHON}" -m uvicorn app:app --host "${HOST}" --port "${PORT}"
