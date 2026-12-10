#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPOSITORY_DIR="$(cd "${PROJECT_DIR}/.." && pwd)"
VENV_DIR="${WTZN_VENV:-${PROJECT_DIR}/.venv}"

log() {
    printf '[WTZN] %s\n' "$*"
}

python_is_supported() {
    "$1" -c 'import sys; raise SystemExit(0 if (3, 10) <= sys.version_info[:2] < (3, 13) else 1)' \
        >/dev/null 2>&1
}

select_python() {
    local candidate=""
    local -a candidates=()

    if [[ -n "${WTZN_PYTHON:-}" ]]; then
        candidates+=("${WTZN_PYTHON}")
    fi
    if [[ -n "${CONDA_PREFIX:-}" ]]; then
        candidates+=("${CONDA_PREFIX}/bin/python")
    fi
    candidates+=(
        "$(command -v python3.12 2>/dev/null || true)"
        "$(command -v python3.11 2>/dev/null || true)"
        "$(command -v python3.10 2>/dev/null || true)"
        "${HOME}/rebot/miniforge3/envs/rebot/bin/python"
        "${HOME}/miniforge3/envs/rebot/bin/python"
        "${HOME}/miniconda3/envs/rebot/bin/python"
        "$(command -v python3 2>/dev/null || true)"
    )

    for candidate in "${candidates[@]}"; do
        [[ -n "${candidate}" && -x "${candidate}" ]] || continue
        if python_is_supported "${candidate}"; then
            printf '%s\n' "${candidate}"
            return 0
        fi
    done

    return 1
}

if [[ -x "${VENV_DIR}/bin/python" ]]; then
    if ! python_is_supported "${VENV_DIR}/bin/python"; then
        log "现有虚拟环境不是受支持的 Python 3.10～3.12：${VENV_DIR}"
        log "请先把它改名备份，或设置 WTZN_VENV 指向新的目录。"
        exit 1
    fi
    PYTHON="${VENV_DIR}/bin/python"
    log "复用现有虚拟环境：${VENV_DIR}"
else
    BASE_PYTHON="$(select_python || true)"
    if [[ -z "${BASE_PYTHON}" ]]; then
        log "没有找到 Python 3.10、3.11 或 3.12。"
        log "可以设置：WTZN_PYTHON=/path/to/python3.12 ./Wit_Rebot_setup_ubuntu.sh"
        exit 1
    fi
    log "使用 $(${BASE_PYTHON} --version 2>&1)：${BASE_PYTHON}"
    if ! "${BASE_PYTHON}" -m venv "${VENV_DIR}"; then
        log "创建虚拟环境失败。Ubuntu 系统 Python 可先安装 python3-venv。"
        exit 1
    fi
    PYTHON="${VENV_DIR}/bin/python"
    log "已创建虚拟环境：${VENV_DIR}"
fi

log "安装/更新 Python 依赖……"
"${PYTHON}" -m pip install --upgrade pip
"${PYTHON}" -m pip install -r "${PROJECT_DIR}/requirements.txt"
"${PYTHON}" -m pip install -e "${REPOSITORY_DIR}/WIT_core[runtime]" -e "${REPOSITORY_DIR}/WIT_sdk"

"${PYTHON}" -c 'import fastapi, uvicorn, yaml, wit_core, wit_rebot_sdk; print("[WTZN] Python 依赖检查通过")'

if [[ "${WTZN_SKIP_RUNTIME:-0}" == "1" ]]; then
    log "已按 WTZN_SKIP_RUNTIME=1 跳过 C++ Runtime 构建。"
else
    log "准备 Wit_Rebot_HT C++ Runtime……"
    WTZN_VENV="${VENV_DIR}" WTZN_PYTHON="${PYTHON}" \
        "${PROJECT_DIR}/Wit_Rebot_build_runtime_ubuntu.sh"
fi

if ! id -nG | tr ' ' '\n' | grep -qx dialout; then
    log "警告：当前用户不在 dialout 组，串口可能没有权限。"
    log "执行 sudo usermod -aG dialout \"${USER}\" 后注销并重新登录。"
fi

log "Ubuntu 基础环境准备完成。"
log "运行 Web：${PROJECT_DIR}/Wit_Rebot_start_ubuntu.sh"
