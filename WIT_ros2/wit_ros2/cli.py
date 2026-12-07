"""统一的双产品 ROS2 工作区命令入口。"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys

from .registry import (
    COMMON_PACKAGES,
    COMMON_WORKSPACE,
    SIMULATION_PACKAGES,
    SIMULATION_WORKSPACE,
    ProductSpec,
    REPOSITORY_ROOT,
    active_product_id,
    available_products,
    load_product,
    validate_common_workspace,
    validate_product,
    validate_simulation_workspace,
)


ENTRYPOINT_REQUIRED_ROS_PACKAGES = {
    "display": ("joint_state_publisher", "joint_state_publisher_gui"),
    "gazebo": (
        "ros_gz_sim",
        "gz_ros2_control",
        "effort_controllers",
        "position_controllers",
    ),
    "mujoco": ("controller_manager", "joint_state_broadcaster"),
    "mujoco_twin": ("controller_manager", "joint_state_broadcaster"),
    "isaac": ("controller_manager", "joint_state_broadcaster"),
}


def _add_product(
    parser: argparse.ArgumentParser,
    *,
    allow_all: bool = False,
) -> None:
    choices = list(available_products())
    if allow_all:
        choices.insert(0, "all")
    default_product = active_product_id()
    parser.add_argument(
        "--product",
        default=default_product,
        choices=choices,
        help=f"机械臂产品（默认读取 configs/active.yaml：{default_product}）",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="WIT 仓库 ROS2 工作区管理")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list", help="列出产品、工作区和ROS包")

    validate = commands.add_parser("validate", help="校验产品配置和package.xml")
    _add_product(validate, allow_all=True)

    build = commands.add_parser("build", help="在指定产品工作区执行 colcon build")
    _add_product(build)
    build.add_argument("--packages-select", nargs="+", help="只构建指定ROS包")

    test = commands.add_parser("test", help="在指定产品工作区执行 colcon test")
    _add_product(test)
    test.add_argument("--packages-select", nargs="+", help="只测试指定ROS包")

    run = commands.add_parser("run", help="运行产品登记的ROS2 launch入口")
    _add_product(run)
    run.add_argument(
        "--entrypoint", required=True,
        help="display、fake、moveit、runtime、gravity、kinematics 或 demo",
    )
    run.add_argument(
        "--launch-arg",
        action="append",
        default=[],
        help="追加ROS launch参数，例如 mode:=menu；可重复指定",
    )
    return parser


def command_list() -> int:
    print("common: 跨产品ROS集成工作区（非产品）")
    print(f"  workspace: {COMMON_WORKSPACE}")
    print(f"  packages: {', '.join(COMMON_PACKAGES)}")
    print("simulation: 顶层仿真后端的ROS适配工作区")
    print(f"  workspace: {SIMULATION_WORKSPACE}")
    print(f"  packages: {', '.join(SIMULATION_PACKAGES)}")
    for product_id in available_products():
        product = load_product(product_id)
        print(f"{product.product_id}: {product.display_name}")
        print(f"  robot_platform: {product.robot_platform}")
        print(f"  motor_variant: {product.motor_variant} ({product.motor_vendor}电机)")
        print(f"  workspace: {product.workspace}")
        for role, packages in product.package_roles.items():
            print(f"  {role}: {', '.join(packages)}")
        print(f"  entrypoints: {', '.join(product.entrypoints)}")
    return 0


def command_validate(product_id: str) -> int:
    selected = available_products() if product_id == "all" else (product_id,)
    failed = False
    common_errors = validate_common_workspace()
    if common_errors:
        failed = True
        print("失败  common")
        for error in common_errors:
            print(f"  - {error}")
    else:
        print(f"通过  common: {len(COMMON_PACKAGES)} 个ROS包")
    simulation_errors = validate_simulation_workspace()
    if simulation_errors:
        failed = True
        print("失败  simulation")
        for error in simulation_errors:
            print(f"  - {error}")
    else:
        print(f"通过  simulation: {len(SIMULATION_PACKAGES)} 个ROS包")
    for item in selected:
        product = load_product(item)
        errors = validate_product(product)
        if errors:
            failed = True
            print(f"失败  {item}")
            for error in errors:
                print(f"  - {error}")
        else:
            print(f"通过  {item}: {len(product.packages)} 个ROS包")
    return 1 if failed else 0


def _require_valid(product_id: str):
    product = load_product(product_id)
    errors = validate_product(product)
    if errors:
        raise RuntimeError("产品工作区校验失败：\n" + "\n".join(errors))
    return product


def _restore_ros_pythonpath(
    environment: dict[str, str] | None = None,
) -> dict[str, str]:
    """Restore ROS Python paths if a caller replaced PYTHONPATH.

    The repository CLI is commonly invoked with ``PYTHONPATH=WIT_ros2``.  A
    plain assignment replaces the paths exported by the ROS setup script and
    makes ament_cmake's Python helpers unable to import ``ament_package``.
    Reconstruct those paths from AMENT_PREFIX_PATH before invoking colcon or a
    launch command.
    """
    result = dict(os.environ if environment is None else environment)
    # ROS Humble on Ubuntu 22.04 is built against the system Python. The user
    # may launch this CLI from a newer Conda environment, so sys.version_info
    # is not necessarily the ABI that ament packages use.
    system_python = "/usr/bin/python3"
    if os.path.isfile(system_python):
        version = subprocess.run(
            [system_python, "-c", "import sys; print(f'python{sys.version_info.major}.{sys.version_info.minor}')"],
            check=True,
            capture_output=True,
            text=True,
        ).stdout.strip()
        python_version = version
    else:
        python_version = f"python{sys.version_info.major}.{sys.version_info.minor}"
    entries: list[str] = []
    for prefix in result.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not prefix:
            continue
        entries.extend(
            [
                os.path.join(prefix, "lib", python_version, "site-packages"),
                os.path.join(prefix, "local", "lib", python_version, "dist-packages"),
            ]
        )
    entries.extend(
        entry
        for entry in result.get("PYTHONPATH", "").split(os.pathsep)
        if entry
    )
    result["PYTHONPATH"] = os.pathsep.join(dict.fromkeys(entries))
    return result


def _sanitize_ros_build_environment(
    environment: dict[str, str],
    ros_distro: str,
) -> dict[str, str]:
    """Keep Conda libraries out of ROS/C++ discovery and linking.

    The management CLI may itself run with the project's Conda Python.  CMake
    treats every ``.../bin`` entry in PATH as a possible installation prefix,
    so merely putting ``/usr/bin`` first is insufficient: it can still select
    Conda's fmt/OpenSSL and mix them with Ubuntu's ROS binaries.  Retain the
    Python executable used for this CLI, but make all child build tools use a
    clean Ubuntu/ROS search path.
    """
    result = dict(environment)
    excluded_roots = {
        os.path.realpath(sys.prefix),
        os.path.realpath(os.path.join(os.path.dirname(__file__), "..", "..", "miniforge3")),
    }

    def keep_path(entry: str) -> bool:
        if not entry:
            return False
        real_entry = os.path.realpath(entry)
        return not any(
            real_entry == root or real_entry.startswith(root + os.sep)
            for root in excluded_roots
        )

    path_variables = (
        "PATH",
        "LD_LIBRARY_PATH",
        "LIBRARY_PATH",
        "CMAKE_PREFIX_PATH",
        "PKG_CONFIG_PATH",
        "CPATH",
        "CPLUS_INCLUDE_PATH",
    )
    for variable in path_variables:
        if variable not in result:
            continue
        result[variable] = os.pathsep.join(
            entry
            for entry in result[variable].split(os.pathsep)
            if keep_path(entry)
        )

    system_paths = [f"/opt/ros/{ros_distro}/bin", "/usr/bin", "/bin"]
    result["PATH"] = os.pathsep.join(
        dict.fromkeys(system_paths + result.get("PATH", "").split(os.pathsep))
    )
    for variable in tuple(result):
        if variable == "CONDA_PREFIX" or variable.startswith("CONDA_PREFIX_"):
            result.pop(variable, None)
    return result


def _ros_setup(ros_distro: str) -> os.PathLike[str]:
    return f"/opt/ros/{ros_distro}/setup.bash"


def _environment_from_setups(setups: list[os.PathLike[str]]) -> dict[str, str]:
    missing = [str(path) for path in setups if not os.path.isfile(path)]
    if missing:
        raise RuntimeError(
            "ROS2工作区尚未构建，缺少：\n"
            + "\n".join(missing)
            + "\n请先运行 wit_ros2 build。"
        )
    source_command = " && ".join(f"source '{path}'" for path in setups)
    dump = subprocess.run(
        ["bash", "-c", f"{source_command} && env -0"],
        check=True,
        capture_output=True,
    ).stdout
    environment = _restore_ros_pythonpath()
    environment.update(
        entry.decode().split("=", 1)
        for entry in dump.split(b"\0")
        if b"=" in entry
    )
    return environment


def _require_entrypoint_dependencies(
    entrypoint: str,
    ros_distro: str,
    environment: dict[str, str],
) -> None:
    """Fail with an actionable message before ros2 launch does."""
    required = ENTRYPOINT_REQUIRED_ROS_PACKAGES.get(entrypoint, ())
    missing = [
        package
        for package in required
        if subprocess.run(
            ["ros2", "pkg", "prefix", package],
            env=environment,
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ).returncode
        != 0
    ]
    if not missing:
        return
    debian_packages = " ".join(
        f"ros-{ros_distro}-{package.replace('_', '-')}" for package in missing
    )
    raise RuntimeError(
        f"入口 {entrypoint!r} 缺少ROS2运行依赖：{', '.join(missing)}\n"
        "请安装后重新运行（无需重新构建工作区）：\n"
        f"  sudo apt update\n  sudo apt install {debian_packages}"
    )


def _run_colcon(product_id: str, verb: str, packages: list[str] | None) -> int:
    product = _require_valid(product_id)
    active_distro = os.environ.get("ROS_DISTRO")
    if active_distro and active_distro != product.ros_distro:
        raise RuntimeError(
            f"当前已加载 ROS_DISTRO={active_distro}，产品要求 {product.ros_distro}"
        )
    common_errors = validate_common_workspace()
    if common_errors:
        raise RuntimeError("公共ROS工作区校验失败：\n" + "\n".join(common_errors))
    simulation_errors = validate_simulation_workspace()
    if simulation_errors:
        raise RuntimeError("仿真ROS工作区校验失败：\n" + "\n".join(simulation_errors))
    common_command = ["colcon", verb]
    if verb == "build":
        common_command.extend(
            [
                "--symlink-install",
                # Reconfigure caches that may have been created while Conda
                # paths were visible to CMake.
                "--cmake-clean-cache",
                "--cmake-args",
                "-DPython3_EXECUTABLE=/usr/bin/python3",
            ]
        )
    environment = _environment_from_setups([_ros_setup(product.ros_distro)])
    environment = _sanitize_ros_build_environment(
        _restore_ros_pythonpath(environment), product.ros_distro
    )
    if shutil.which("colcon", path=environment.get("PATH")) is None:
        raise RuntimeError("未找到 colcon，请先安装 ROS2 构建工具")
    common_result = subprocess.run(
        common_command, cwd=COMMON_WORKSPACE, env=environment, check=False
    ).returncode
    if common_result != 0:
        return common_result

    common_setup = COMMON_WORKSPACE / "install" / "setup.bash"
    if common_setup.is_file():
        dump = subprocess.run(
            ["bash", "-c", f"source '{common_setup}' && env -0"],
            env=environment,
            check=True,
            capture_output=True,
        ).stdout
        environment.update(
            entry.decode().split("=", 1)
            for entry in dump.split(b"\0")
            if b"=" in entry
        )
        environment = _sanitize_ros_build_environment(
            _restore_ros_pythonpath(environment), product.ros_distro
        )

    simulation_command = ["colcon", verb]
    if verb == "build":
        simulation_command.extend(["--symlink-install"])
    simulation_result = subprocess.run(
        simulation_command,
        cwd=SIMULATION_WORKSPACE,
        env=environment,
        check=False,
    ).returncode
    if simulation_result != 0:
        return simulation_result
    simulation_setup = SIMULATION_WORKSPACE / "install" / "setup.bash"
    if simulation_setup.is_file():
        dump = subprocess.run(
            ["bash", "-c", f"source '{simulation_setup}' && env -0"],
            env=environment,
            check=True,
            capture_output=True,
        ).stdout
        environment.update(
            entry.decode().split("=", 1)
            for entry in dump.split(b"\0")
            if b"=" in entry
        )
        environment = _sanitize_ros_build_environment(
            _restore_ros_pythonpath(environment), product.ros_distro
        )

    command = ["colcon", verb]
    if verb == "build":
        command.extend(
            [
                "--symlink-install",
                "--cmake-clean-cache",
                "--cmake-args",
                "-DPython3_EXECUTABLE=/usr/bin/python3",
            ]
        )
    if packages:
        unknown = sorted(set(packages) - set(product.packages))
        if unknown:
            raise ValueError("请求了未登记ROS包：" + ", ".join(unknown))
        command.extend(["--packages-select", *packages])
    return subprocess.run(
        command, cwd=product.workspace, env=environment, check=False
    ).returncode


def workspace_environment(product: ProductSpec) -> dict[str, str]:
    """Load a product's ROS environment for launchers and applications."""
    common_setup = COMMON_WORKSPACE / "install" / "setup.bash"
    product_setup = product.workspace / "install" / "setup.bash"
    simulation_setup = SIMULATION_WORKSPACE / "install" / "setup.bash"
    environment = _environment_from_setups(
        [_ros_setup(product.ros_distro), common_setup, simulation_setup, product_setup]
    )
    if shutil.which("ros2", path=environment.get("PATH")) is None:
        raise RuntimeError(f"ROS2 {product.ros_distro} 环境中找不到 ros2")
    # Commissioning-backed ROS2 entries must consume the controller profile
    # belonging to the selected product. The launcher checks this before it
    # can open witd or any hardware transport.
    environment["WIT_EXPECTED_PRODUCT"] = product.config_product
    environment["WIT_REBOT_ROOT"] = str(REPOSITORY_ROOT)
    project_python = (
        REPOSITORY_ROOT / "miniforge3" / "envs" / "wit-rebot" / "bin" / "python"
    )
    if project_python.is_file():
        environment["WIT_PYTHON_EXECUTABLE"] = str(project_python)
    return environment


def command_run(
    product_id: str,
    entrypoint: str,
    launch_arguments: list[str] | None = None,
) -> int:
    product = _require_valid(product_id)
    try:
        command = product.entrypoints[entrypoint]
    except KeyError as exc:
        choices = ", ".join(product.entrypoints)
        raise KeyError(f"未知入口 {entrypoint!r}；可选入口：{choices}") from exc
    environment = workspace_environment(product)
    _require_entrypoint_dependencies(entrypoint, product.ros_distro, environment)
    with subprocess.Popen(
        [*command, *(launch_arguments or [])],
        cwd=REPOSITORY_ROOT,
        env=environment,
    ) as launch:
        while True:
            try:
                return launch.wait()
            except KeyboardInterrupt:
                # The terminal SIGINT also reaches ros2 launch and witd.
                # Keep the caller's product lock until launch finishes cleanup.
                continue


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "list":
        return command_list()
    if args.command == "validate":
        return command_validate(args.product)
    if args.command == "build":
        return _run_colcon(args.product, "build", args.packages_select)
    if args.command == "test":
        return _run_colcon(args.product, "test", args.packages_select)
    if args.command == "run":
        # Ctrl+C can also cancel environment setup before launch is created.
        try:
            return command_run(args.product, args.entrypoint, args.launch_arg)
        except KeyboardInterrupt:
            return 130
    raise AssertionError(f"未处理命令：{args.command}")
