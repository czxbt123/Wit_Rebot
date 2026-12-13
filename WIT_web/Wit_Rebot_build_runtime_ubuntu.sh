#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPOSITORY_DIR="$(cd "${PROJECT_DIR}/.." && pwd)"
VENV_DIR="${WTZN_VENV:-${PROJECT_DIR}/.venv}"
PYTHON="${WTZN_PYTHON:-${VENV_DIR}/bin/python}"
BUILD_DIR="${WTZN_RUNTIME_BUILD_DIR:-${REPOSITORY_DIR}/build/wit-rebot-ht-check}"
WITD="${BUILD_DIR}/WIT_runtime/witd"
SDK_DIR="${WTZN_HT_SDK_DIR:-${REPOSITORY_DIR}/.cache/Panthera-HT_SDK}"
SDK_REPOSITORY="https://github.com/HighTorque-Robotics/Panthera-HT_SDK.git"
SDK_COMMIT="c3c2831ea7f3779d5f5d4fce562440b5731aed44"
RUCKIG_DIR="${WTZN_RUCKIG_DIR:-${REPOSITORY_DIR}/.cache/ruckig}"
RUCKIG_REPOSITORY="https://github.com/pantor/ruckig.git"
RUCKIG_COMMIT="7de6b1035e1cad509251b31b3287d10fbcda6baf"

log() {
    printf '[WTZN] %s\n' "$*"
}

fail() {
    log "错误：$*"
    exit 1
}

install_system_dependencies() {
    local -a packages=(
        build-essential
        cmake
        git
        pkg-config
        libglib2.0-dev
        libserialport-dev
        liburdfdom-dev
        libyaml-cpp-dev
    )
    local package=""
    local -a missing=()

    command -v dpkg-query >/dev/null 2>&1 \
        || fail "此自动安装脚本目前仅支持 Ubuntu/Debian。"
    for package in "${packages[@]}"; do
        if ! dpkg-query -W -f='${Status}' "${package}" 2>/dev/null \
            | grep -qx 'install ok installed'; then
            missing+=("${package}")
        fi
    done

    if (( ${#missing[@]} == 0 )); then
        log "C++ Runtime 系统依赖已就绪。"
        return
    fi

    log "需要安装 C++ Runtime 系统依赖：${missing[*]}"
    if (( EUID == 0 )); then
        apt-get update
        apt-get install -y "${missing[@]}"
    elif command -v sudo >/dev/null 2>&1; then
        log "系统可能要求输入当前用户密码。"
        sudo apt-get update
        sudo apt-get install -y "${missing[@]}"
    else
        fail "缺少 sudo；请由管理员安装：${missing[*]}"
    fi
}

prepare_high_torque_sdk() {
    mkdir -p "$(dirname "${SDK_DIR}")"

    if [[ ! -d "${SDK_DIR}/.git" ]]; then
        if [[ -e "${SDK_DIR}" ]]; then
            fail "SDK 路径已存在但不是 Git 仓库：${SDK_DIR}"
        fi
        log "获取高擎 Panthera-HT C++ SDK（固定兼容版本）……"
        git init -q "${SDK_DIR}"
        git -C "${SDK_DIR}" remote add origin "${SDK_REPOSITORY}"
    fi

    if ! git -C "${SDK_DIR}" cat-file -e "${SDK_COMMIT}^{commit}" 2>/dev/null; then
        log "下载高擎 SDK 提交 ${SDK_COMMIT:0:8}……"
        git -C "${SDK_DIR}" fetch --depth 1 origin "${SDK_COMMIT}"
    fi
    git -C "${SDK_DIR}" checkout -q --detach "${SDK_COMMIT}"

    [[ -f "${SDK_DIR}/panthera_cpp/motor_cpp/CMakeLists.txt" ]] \
        || fail "高擎 SDK 内容不完整：${SDK_DIR}"
    log "高擎 SDK 已就绪：${SDK_DIR}"
}

prepare_ruckig() {
    mkdir -p "$(dirname "${RUCKIG_DIR}")"

    if [[ ! -d "${RUCKIG_DIR}/.git" ]]; then
        if [[ -e "${RUCKIG_DIR}" ]]; then
            fail "Ruckig 路径已存在但不是 Git 仓库：${RUCKIG_DIR}"
        fi
        log "获取 Ruckig 轨迹库（v0.9.2）……"
        git init -q "${RUCKIG_DIR}"
        git -C "${RUCKIG_DIR}" remote add origin "${RUCKIG_REPOSITORY}"
    fi

    if ! git -C "${RUCKIG_DIR}" cat-file -e "${RUCKIG_COMMIT}^{commit}" 2>/dev/null; then
        git -C "${RUCKIG_DIR}" fetch --depth 1 origin "${RUCKIG_COMMIT}"
    fi
    git -C "${RUCKIG_DIR}" checkout -q --detach "${RUCKIG_COMMIT}"

    [[ -f "${RUCKIG_DIR}/CMakeLists.txt" ]] \
        || fail "Ruckig 内容不完整：${RUCKIG_DIR}"
    log "Ruckig 已就绪：${RUCKIG_DIR}"
}

[[ -x "${PYTHON}" ]] || fail "未找到 Web Python 环境：${PYTHON}"

runtime_sources_are_newer() {
    find \
        "${REPOSITORY_DIR}/WIT_core" \
        "${REPOSITORY_DIR}/WIT_runtime" \
        "${REPOSITORY_DIR}/configs" \
        "${REPOSITORY_DIR}/CMakeLists.txt" \
        "${PROJECT_DIR}/Wit_Rebot_build_runtime_ubuntu.sh" \
        -type f -newer "${WITD}" -print -quit 2>/dev/null | grep -q .
}

if [[ -x "${WITD}" && "${WTZN_REBUILD_RUNTIME:-0}" != "1" ]] \
    && ! runtime_sources_are_newer; then
    log "复用已经编译的 Wit_Rebot_HT Runtime：${WITD}"
    "${WITD}" --self-test
    exit 0
fi

if [[ -x "${WITD}" ]]; then
    log "检测到 Runtime 源码或配置已更新，将重新编译 witd……"
fi

install_system_dependencies
prepare_high_torque_sdk
prepare_ruckig

CMEEL_PREFIX="$(${PYTHON} - <<'PY'
from pathlib import Path
import site

for candidate in site.getsitepackages():
    prefix = Path(candidate) / "cmeel.prefix"
    if prefix.is_dir():
        print(prefix)
        break
else:
    raise SystemExit("pin/cmeel.prefix not found in the Web Python environment")
PY
)"
CMAKE_PREFIXES="${CMEEL_PREFIX}"
if [[ -n "${WTZN_CMAKE_PREFIX_PATH_EXTRA:-}" ]]; then
    CMAKE_PREFIXES="${WTZN_CMAKE_PREFIX_PATH_EXTRA};${CMAKE_PREFIXES}"
fi

log "配置 Wit_Rebot_HT C++ Runtime……"
cmake -S "${REPOSITORY_DIR}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DWIT_BUILD_TESTS=OFF \
    -DWIT_BUILD_RUNTIME=ON \
    -DWIT_WITH_PINOCCHIO=ON \
    -DWIT_WITH_HIGH_TORQUE=ON \
    -DWIT_HIGH_TORQUE_SDK_SOURCE_DIR="${SDK_DIR}/panthera_cpp/motor_cpp" \
    -DWIT_RUCKIG_SOURCE_DIR="${RUCKIG_DIR}" \
    -DPython3_EXECUTABLE="${PYTHON}" \
    -DCMAKE_PREFIX_PATH="${CMAKE_PREFIXES}" \
    -DWIT_ROBOT_PROFILE="${REPOSITORY_DIR}/configs/robots/Wit_Rebot_HT_v1.yaml" \
    -DWIT_CALIBRATION_PROFILE="${REPOSITORY_DIR}/configs/calibrations/Wit_Rebot_HT_arm.yaml" \
    -DWIT_GRAVITY_PROFILE="${REPOSITORY_DIR}/configs/controllers/Wit_Rebot_HT/gravity.yaml" \
    -DWIT_MIT_PROFILE="${REPOSITORY_DIR}/configs/controllers/Wit_Rebot_HT/mit.yaml" \
    -DWIT_POSVEL_PROFILE="${REPOSITORY_DIR}/configs/controllers/Wit_Rebot_HT/posvel.yaml" \
    -DWIT_SAFETY_PROFILE="${REPOSITORY_DIR}/configs/controllers/Wit_Rebot_HT/safety.yaml" \
    -DWIT_DEPLOYMENT_PROFILE="${REPOSITORY_DIR}/configs/deployments/Wit_Rebot_HT_linux.yaml" \
    -DWIT_DEFAULT_URDF_PATH="${REPOSITORY_DIR}/WIT_description/urdf/Wit_Rebot_HT.urdf"

log "编译 Wit_Rebot_HT C++ Runtime……"
cmake --build "${BUILD_DIR}" --target witd --parallel "$(nproc)"

[[ -x "${WITD}" ]] || fail "编译结束但没有生成 witd：${WITD}"
log "执行离线自检（不会连接或使能电机）……"
"${WITD}" --self-test
log "Wit_Rebot_HT Runtime 已就绪：${WITD}"
