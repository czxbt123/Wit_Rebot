#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${PROJECT_DIR}/.."
VENV_DIR="$(realpath -m "${WTZN_VENV:-${PROJECT_DIR}/.venv}")"
PYTHON="${VENV_DIR}/bin/python"
SETUP="${PROJECT_DIR}/Wit_Rebot_setup_ubuntu.sh"
HOST="${WTZN_HOST:-127.0.0.1}"
PORT="${WTZN_PORT:-8088}"
URL="http://${HOST}:${PORT}"
unset PYTHONPATH PYTHONHOME

log() {
    printf '[WTZN] %s\n' "$*"
}

if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--web-only" ) ]]; then
    log "用法：$0 [--web-only]"
    exit 2
fi
export WTZN_WEB_ONLY=0
if [[ "${1:-}" == "--web-only" || "${WTZN_SKIP_RUNTIME:-0}" == "1" ]]; then
    export WTZN_WEB_ONLY=1
fi

if [[ ! -x "${PYTHON}" ]]; then
    log "未找到 Web 虚拟环境，开始首次安装……"
    "${SETUP}" "$@"
elif ! "${SETUP}" --check "$@"; then
    log "环境检查未通过。请正常关闭旧服务后重新运行 ${SETUP} $*"
    log "仅使用网页或连接已有服务，可用 $0 --web-only 跳过本机 runtime 检查。"
    exit 1
fi

cd "${PROJECT_DIR}"

if "${PYTHON}" - "${URL}/api/status" <<'PY' >/dev/null 2>&1
import json
import os
import sys
from urllib.request import urlopen

with urlopen(sys.argv[1], timeout=0.4) as response:
    payload = json.load(response)
from app import APP_VERSION, UI_BUILD
compatible = (
    payload.get("app_version") == APP_VERSION
    and payload.get("ui_build") == UI_BUILD
    and payload.get("web_only") is (os.environ["WTZN_WEB_ONLY"] == "1")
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
    log "端口 ${HOST}:${PORT} 已被旧版、其他启动模式或其他服务占用。"
    log "请先在原 Web 终端按 Ctrl+C，再重新运行本脚本。"
    log "不要改用 8089，否则浏览器可能继续连接旧版后端。"
    exit 1
fi

log "启动 WTZN Motion Studio：${URL}"
if [[ "${WTZN_WEB_ONLY}" == "1" ]]; then
    log "仅网页模式，不会自动启动 witd。"
else
    log "普通连接使用本机 witd（127.0.0.1:8765）。"
fi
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
