#!/usr/bin/env bash

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPOSITORY_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
ROS_SETUP="/opt/ros/humble/setup.bash"
ROS_PYTHON="/usr/bin/python3"
PRODUCT_ID="panthera_ht_rebot_v1"
COMMANDER_PACKAGE="panthera_moveit_commander"
EXAMPLE_NAMES=(
  04_run_move_home
  05_run_inverse_kinematics
  06_run_joint_position_velocity
  07_run_synchronized_joint_arrival
  08_run_cartesian_position_velocity
  09_run_quintic_zero_velocity_interpolation
  10_run_joint_sine_trajectory
  11_run_cartesian_sine_trajectory
  13_run_draw_circle
  14_run_draw_heart
  15_run_draw_text
  16_run_pick_red_cube
)

usage() {
  cat <<'EOF'
用法：panthera_ht.sh <命令>

命令：
  validate  校验工作区结构（不启动 ROS 节点）
  build     构建公共工作区和 Panthera-HT 工作区
  test      运行工作区测试
  display   启动关节滑块和 RViz 模型显示
  moveit    启动 MockSystem、MoveIt 和 RViz（仿真规划执行）
  runtime   启动真实机械臂 MoveIt（需要先启动 witd --serve）
  gravity   启动重力补偿菜单：gravity [free|damped|velocity_lock]
  mit       启动现有 MIT 运动学控制台（Pinocchio FK/IK）
  posvel    启动现有 POS_VEL 运动学控制台（Pinocchio FK/IK）
  examples  列出可通过 ROS2 运行的应用 Demo
  example   运行一个 Demo：example <名称> [ROS参数]
  help      显示本帮助

示例：
  ./WIT_ros2/scripts/panthera_ht.sh build
  ./WIT_ros2/scripts/panthera_ht.sh moveit
  ./WIT_ros2/scripts/panthera_ht.sh gravity damped
  ./WIT_ros2/scripts/panthera_ht.sh mit
  ./WIT_ros2/scripts/panthera_ht.sh example 05_run_inverse_kinematics
EOF
}

die() {
  printf '错误：%s\n' "$*" >&2
  exit 1
}

setup_environment() {
  [[ -f "${ROS_SETUP}" ]] || die "未找到 ${ROS_SETUP}"
  # shellcheck disable=SC1091
  set +u
  source "${ROS_SETUP}"
  set -u
  export PYTHONPATH="${REPOSITORY_ROOT}/WIT_ros2${PYTHONPATH:+:${PYTHONPATH}}"
  export WIT_REBOT_ROOT="${REPOSITORY_ROOT}"
  export WIT_EXPECTED_PRODUCT="PANTHERA_HT_V1"
  if [[ -z "${WIT_PYTHON_EXECUTABLE:-}" &&
    -x "${REPOSITORY_ROOT}/miniforge3/envs/wit-rebot/bin/python" ]]; then
    export WIT_PYTHON_EXECUTABLE="${REPOSITORY_ROOT}/miniforge3/envs/wit-rebot/bin/python"
  fi
  cd "${REPOSITORY_ROOT}"
}

setup_workspace_environment() {
  local common_setup="${REPOSITORY_ROOT}/WIT_ros2/workspaces/common/install/setup.bash"
  local product_setup="${REPOSITORY_ROOT}/WIT_ros2/workspaces/${PRODUCT_ID}/install/setup.bash"

  setup_environment
  [[ -f "${common_setup}" ]] || die "公共工作区尚未构建，请先运行 build"
  [[ -f "${product_setup}" ]] || die "产品工作区尚未构建，请先运行 build"
  set +u
  # shellcheck disable=SC1090
  source "${common_setup}"
  # shellcheck disable=SC1090
  source "${product_setup}"
  set -u
  export PYTHONPATH="${REPOSITORY_ROOT}/WIT_ros2${PYTHONPATH:+:${PYTHONPATH}}"
}

run_cli() {
  "${ROS_PYTHON}" -m wit_ros2 "$@"
}

acquire_product_lock() {
  local lock_root="${XDG_RUNTIME_DIR:-/tmp}"
  local lock_file="${lock_root}/wit_ros2_${PRODUCT_ID}.lock"

  command -v flock >/dev/null 2>&1 || die "未找到 flock，无法保证 ROS 节点单实例运行"
  exec 9>"${lock_file}"
  if ! flock -n 9; then
    die "${PRODUCT_ID} 已有启动实例；请先在旧终端按 Ctrl+C"
  fi
}

run_entrypoint() {
  local entrypoint="$1"
  acquire_product_lock
  exec "${ROS_PYTHON}" -m wit_ros2 run \
    --product "${PRODUCT_ID}" \
    --entrypoint "${entrypoint}"
}

list_examples() {
  cat <<'EOF'
ROS2 应用 Demo（会规划并执行运动）：
  04_run_move_home
  05_run_inverse_kinematics
  06_run_joint_position_velocity
  07_run_synchronized_joint_arrival
  08_run_cartesian_position_velocity
  09_run_quintic_zero_velocity_interpolation
  10_run_joint_sine_trajectory
  11_run_cartesian_sine_trajectory
  13_run_draw_circle
  14_run_draw_heart
  15_run_draw_text
  16_run_pick_red_cube

运行前请在另一终端执行：panthera_ht.sh moveit
执行运动：panthera_ht.sh example 04_run_move_home
EOF
}

is_known_example() {
  local requested="$1"
  local known
  for known in "${EXAMPLE_NAMES[@]}"; do
    [[ "${known}" == "${requested}" ]] && return 0
  done
  return 1
}

run_example() {
  local example_name="$1"
  shift

  is_known_example "${example_name}" || {
    list_examples >&2
    die "未知或不应直接运行的示例：${example_name}"
  }
  ros2 pkg executables "${COMMANDER_PACKAGE}" | awk '{print $2}' | grep -Fxq "${example_name}" ||
    die "示例 ${example_name} 尚未构建，请先运行 build"
  ros2 node list 2>/dev/null | grep -Fxq '/move_group' ||
    die "MoveIt 尚未运行；请先在另一终端执行 panthera_ht.sh moveit"

  exec ros2 run "${COMMANDER_PACKAGE}" "${example_name}" "$@"
}

main() {
  local command_name="${1:-help}"

  case "${command_name}" in
    help|-h|--help)
      usage
      ;;
    validate)
      setup_environment
      run_cli validate --product "${PRODUCT_ID}"
      ;;
    build)
      setup_environment
      run_cli build --product "${PRODUCT_ID}"
      ;;
    test)
      setup_environment
      run_cli test --product "${PRODUCT_ID}"
      ;;
    display|moveit|runtime)
      setup_environment
      run_entrypoint "${command_name}"
      ;;
    gravity)
      setup_workspace_environment
      acquire_product_lock
      local gravity_mode="${2:-menu}"
      [[ "${gravity_mode}" == "menu" || "${gravity_mode}" == "free" ||
        "${gravity_mode}" == "damped" ||
        "${gravity_mode}" == "velocity_lock" ]] ||
        die "重力模式必须是 menu、free、damped 或 velocity_lock"
      exec ros2 launch wit_runtime_ros2_control gravity.launch.py mode:="${gravity_mode}"
      ;;
    mit|posvel)
      setup_workspace_environment
      acquire_product_lock
      exec ros2 launch wit_runtime_ros2_control kinematics.launch.py mode:="${command_name}"
      ;;
    fake)
      setup_environment
      run_entrypoint moveit
      ;;
    examples)
      list_examples
      ;;
    example)
      [[ $# -ge 2 ]] || {
        list_examples >&2
        die "缺少示例名称"
      }
      setup_workspace_environment
      local example_name="$2"
      shift 2
      run_example "${example_name}" "$@"
      ;;
    *)
      usage >&2
      die "未知命令：${command_name}"
      ;;
  esac
}

main "$@"
