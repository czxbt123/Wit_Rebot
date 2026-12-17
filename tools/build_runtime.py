"""Build only the active deployment. Run with the project Python."""
import argparse
from pathlib import Path
import sys
import sysconfig

from setup import CACHE, ROOT, ROS, Setup, sha256

sys.path.insert(0, str(ROOT))
from WIT_commissioning.common.witd_launcher import active_file, verify_witd
from WIT_runtime.cmake.active_profile import resolve


def stale_library_entries(cache, prefix):
    """Invalidate only cached library paths tied to a different Python environment."""
    if not cache.is_file():
        return []
    flags = []
    for line in cache.read_text(encoding="utf-8").splitlines():
        key, _, value = line.partition("=")
        if not value.startswith("/") or "/cmeel.prefix/" not in value:
            continue
        name, _, kind = key.partition(":")
        if kind in ("PATH", "FILEPATH", "UNINITIALIZED") and not Path(value).is_relative_to(prefix):
            flags.append("-U" + name)
    return flags


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--build-dir", type=Path, help="isolated verification build")
    args = parser.parse_args()
    setup = Setup(args.dry_run)
    active = ROOT / "configs/active.yaml"
    profiles = dict(resolve(ROOT, active))
    runtime = active_file("deployment")[1]["runtime"]
    executable = ROOT / runtime["executable"]
    build = (args.build_dir or executable.parents[1]).resolve()
    build.relative_to((ROOT / "build").resolve())
    if args.check:
        import coal, pinocchio, pexpect, meshcat
        binary = build / "WIT_runtime/witd"
        print(verify_witd(str(binary)))
        metadata = build / "WIT_runtime/active_paths.txt"
        if metadata.is_file():
            expected = {f"WIT_{k}={p.as_posix()} {sha256(p)}" for k, p in profiles.items()}
            if set(metadata.read_text().splitlines()) != expected:
                raise ValueError("编译配置与当前产品不一致，请重新构建")
        else:
            raise SystemExit("未找到已链接的产品清单，请使用项目 Python 运行 tools/build_runtime.py")
        return

    prefixes = [Path(sysconfig.get_path("purelib")) / "cmeel.prefix"]
    if list(ROS.glob("lib/*/cmake/ruckig/ruckig-config.cmake")):
        prefixes.append(ROS)
    else:
        source, prefix = CACHE / "ruckig-0.9.2", CACHE / "ruckig-0.9.2-install"
        if not source.exists():
            setup.run("git", "clone", "--branch", "v0.9.2", "--depth", "1",
                      "https://github.com/pantor/ruckig.git", source)
        setup.run("cmake", "-S", source, "-B", source / "build", "-DBUILD_TESTS=OFF",
                  "-DBUILD_EXAMPLES=OFF", "-DBUILD_CLOUD_CLIENT=OFF", f"-DCMAKE_INSTALL_PREFIX={prefix}")
        setup.run("cmake", "--build", source / "build", "--parallel", "2", "--target", "install")
        prefixes.append(prefix)
    ht = runtime["transport"]["type"] == "high_torque_sdk_serial"
    flags = stale_library_entries(build / "CMakeCache.txt", prefixes[0])
    if ht:
        sdk = CACHE / "Panthera-HT_SDK"
        setup.checkout(sdk, "HighTorque-Robotics/Panthera-HT_SDK",
                       "c3c2831ea7f3779d5f5d4fce562440b5731aed44")
        flags.append(f"-DWIT_HIGH_TORQUE_SDK_SOURCE_DIR={sdk}/panthera_cpp/motor_cpp")
        serial = CACHE / "libserialport/root/usr"
        if (serial / "include/libserialport.h").is_file():
            flags += [f"-DCMAKE_LIBRARY_PATH={serial}/lib/x86_64-linux-gnu",
                      f"-DWIT_SERIALPORT_INCLUDE_DIR={serial}/include"]
    setup.run("cmake", "-S", ROOT, "-B", build, f"-DPython3_EXECUTABLE={sys.executable}",
              "-DCMAKE_PREFIX_PATH=" + ";".join(map(str, prefixes)), "-DWIT_WITH_PINOCCHIO=ON",
              f"-DWIT_WITH_HIGH_TORQUE={'ON' if ht else 'OFF'}", "-DWIT_BUILD_TESTS=ON",
              "-DWIT_BUILD_RUNTIME=ON", "-DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON",
              f"-DWIT_ACTIVE_CONFIG={active}", *flags)
    setup.run("cmake", "--build", build, "--parallel", "2")
    setup.run("ctest", "--test-dir", build, "--output-on-failure")


if __name__ == "__main__":
    main()
