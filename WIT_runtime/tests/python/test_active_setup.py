import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from WIT_runtime.cmake.active_profile import resolve
from tools import setup
from tools.setup import DEPENDENCIES, check_web_assets, resolve as setup_order


ROOT = Path(__file__).resolve().parents[3]


def test_miniforge_bootstrap_checks_before_install(tmp_path, monkeypatch):
    monkeypatch.setattr(setup, "CACHE", tmp_path / "cache")
    monkeypatch.setattr(setup, "FORGE", tmp_path / "miniforge3")
    monkeypatch.setattr(setup, "CONDA", setup.FORGE / "bin/conda")
    installer = b"mock installer"
    monkeypatch.setattr(setup, "MINIFORGE_SHA256", hashlib.sha256(installer).hexdigest())
    payload = b"corrupt download"
    runner = setup.Setup()
    calls = []

    def run(command, *args):
        calls.append(command)
        if command == "curl":
            version = setup.MINIFORGE_VERSION
            url = (f"https://github.com/conda-forge/miniforge/releases/download/{version}/"
                   f"Miniforge3-{version}-Linux-x86_64.sh")
            assert url in args
            args[-1].write_bytes(payload)
        else:
            assert command == "bash"
            assert args[0].suffix == ".sh"
            assert args[1:] == ("-b", "-p", setup.FORGE)
            assert args[0].read_bytes() == installer
            setup.CONDA.parent.mkdir(parents=True)
            setup.CONDA.touch()

    monkeypatch.setattr(runner, "run", run)
    with pytest.raises(ValueError, match="SHA256"):
        runner.bootstrap()
    assert calls == ["curl"]
    payload = installer
    runner.bootstrap()
    runner.bootstrap()
    assert calls == ["curl", "curl", "bash"]
    assert not list(setup.CACHE.glob("*.sh"))


def test_miniforge_resumes_after_retries_and_restart(tmp_path, monkeypatch):
    target = tmp_path / "installer.sh"
    original = b"123456789"
    monkeypatch.setattr(setup, "MINIFORGE_BYTES", len(original))
    monkeypatch.setattr(setup, "MINIFORGE_SHA256", hashlib.sha256(original).hexdigest())
    monkeypatch.setattr(setup.time, "sleep", lambda seconds: None)
    offsets = []

    def transfer(*args):
        assert args[args.index("-C") + 1] == "-"
        assert args[-1] == target
        offset = target.stat().st_size if target.exists() else 0
        offsets.append(offset)
        with target.open("ab") as stream:
            if offset < 4:
                stream.write(original[offset:offset + 1])
                raise subprocess.CalledProcessError(56, args)
            stream.write(original[offset:])

    monkeypatch.setattr(setup.Setup, "run", transfer)
    with pytest.raises(ValueError, match="curl 56.*续传"):
        setup.Setup().download_miniforge("url", target)
    assert offsets == [0, 1, 2, 3]
    assert target.read_bytes() == original[:4]
    setup.Setup().download_miniforge("url", target)
    assert target.read_bytes() == original
    setup.Setup().download_miniforge("url", target)
    assert offsets == [0, 1, 2, 3, 4]


@pytest.mark.parametrize("unsupported", [True, False])
def test_miniforge_restarts_if_resume_is_unusable(tmp_path, monkeypatch, unsupported):
    target = tmp_path / "installer.sh"
    target.write_bytes(b"bad prefix")
    monkeypatch.setattr(setup.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(setup, "MINIFORGE_SHA256", hashlib.sha256(b"good").hexdigest())
    runner = setup.Setup()
    attempts = []

    def transfer(*args):
        attempts.append(target.exists())
        if target.exists() and unsupported:
            raise subprocess.CalledProcessError(33, args)
        with target.open("ab") as stream:
            stream.write(b"good")

    monkeypatch.setattr(runner, "run", transfer)
    runner.download_miniforge("url", target)
    assert attempts == [True, False]
    assert target.read_bytes() == b"good"


def test_setup_is_selective_and_deduplicated():
    assert setup_order(["mujoco", "gazebo", "ros2"]) == ["runtime", "mujoco", "ros2", "gazebo"]
    assert setup_order(["web"]) == ["runtime", "web"]
    assert setup_order(["web", "runtime"]) == ["runtime", "web"]
    assert setup_order(["web"], web_only=True) == ["web"]
    assert setup_order(["web", "ros2"], web_only=True) == ["web", "runtime", "ros2"]
    assert "vision" not in setup_order(["isaac", "lerobot"])
    proc = subprocess.run([str(ROOT / "Wit_Rebot_setup.sh"), "--dry-run", *DEPENDENCIES],
                          check=True, cwd="/tmp", capture_output=True, text=True)
    assert proc.stdout.count("[runtime]") == 1
    assert proc.stdout.count("计划完成") == len(DEPENDENCIES)


def test_build_rejects_mixed_deployment(tmp_path):
    source = ROOT / "configs/active.yaml"
    assert dict(resolve(ROOT, source))["DEFAULT_URDF_PATH"].is_file()
    config = yaml.safe_load(source.read_text())
    config["deployment"] = "configs/deployments/Wit_Rebot_DM_linux.yaml"
    selector = tmp_path / "invalid.yaml"
    selector.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="transport"):
        dict(resolve(ROOT, selector))


def test_adapters_have_local_setup():
    for folder in ("commissioning", "runtime", "web", "ros2", "gazebo", "mujoco", "isaac_sim", "vision", "lerobot"):
        script = ROOT / f"WIT_{folder}/Wit_Rebot_setup_ubuntu.sh"
        subprocess.run([str(script), "--dry-run"], check=True, cwd="/tmp", capture_output=True)


@pytest.mark.parametrize("options,skip", [([], "0"), (["--web-only"], "0"), ([], "1")])
def test_web_install_plan(tmp_path, options, skip):
    venv = tmp_path / "web env"
    env = dict(os.environ, WTZN_VENV=str(venv), WTZN_SKIP_RUNTIME=skip)
    proc = subprocess.run([ROOT / "WIT_web/Wit_Rebot_setup_ubuntu.sh", "--dry-run", *options],
                          cwd=tmp_path, env=env, check=True, capture_output=True, text=True)
    direct = not options and skip == "0"
    assert ("[runtime]" in proc.stdout) == direct
    assert ("tools/build_runtime.py" in proc.stdout) == direct
    assert "WIT_web/requirements.txt" in proc.stdout
    assert "WIT_core[runtime]" not in proc.stdout
    assert all(f"[{name}]" not in proc.stdout for name in ("vision", "ros2", "gazebo", "isaac"))
    assert not venv.exists()


def test_web_install_detects_missing_frontend_assets(tmp_path):
    check_web_assets(ROOT / "WIT_web/static")
    (tmp_path / "index.html").write_text('<script src="/static/assets/missing.js"></script>')
    with pytest.raises(FileNotFoundError, match="missing.js"):
        check_web_assets(tmp_path)


@pytest.mark.parametrize("running,build,web_only,server_mode,code", [
    ("0.7.0", "new", True, True, 1),
    ("0.8.0", "old", True, True, 1),
    ("0.8.0", "new", True, True, 0),
    ("0.8.0", "new", True, False, 1),
    ("0.8.0", "new", False, True, 1),
    ("0.8.0", "new", False, False, 0),
    ("0.8.0", "new", False, None, 1),
])
def test_web_start_reuses_only_the_matching_server(tmp_path, running, build, web_only, server_mode, code):
    """Exercise the real shell probe with fake status and socket, never opening a port."""
    web = tmp_path / "WIT_web"
    binary = web / ".venv/bin/python"
    binary.parent.mkdir(parents=True)
    launcher = web / "Wit_Rebot_start_ubuntu.sh"
    shutil.copy(ROOT / "WIT_web" / launcher.name, launcher)
    setup = web / "Wit_Rebot_setup_ubuntu.sh"
    options = ["--web-only"] if web_only else []
    check_args = " ".join(["--check", *options])
    setup.write_text(f'#!/bin/bash\n[[ "$*" == "{check_args}" && "$WTZN_WEB_ONLY" == "{int(web_only)}" ]]\n')
    setup.chmod(0o755)
    (web / "app.py").write_text('APP_VERSION = "0.8.0"\nUI_BUILD = "new"\n')
    binary.write_text(f'''#!{sys.executable}
import contextlib, io, json, socket, sys, types, urllib.request
sys.path.insert(0, ".")
assert sys.argv.pop(1) == "-"
status = dict(app_version="{running}", ui_build="{build}", protocol="WIT_RPC/1",
              connected=False, motors=[], web_only={server_mode})
urllib.request.urlopen = lambda *a, **k: io.StringIO(json.dumps(status))
socket.socket = lambda: contextlib.nullcontext(types.SimpleNamespace(connect_ex=lambda address: 0))
exec(sys.stdin.read())
''')
    binary.chmod(0o755)
    env = dict(os.environ, WTZN_VENV=str(web / ".venv"), WTZN_OPEN_BROWSER="0", WTZN_SKIP_RUNTIME="0")
    proc = subprocess.run([launcher, *options], cwd=tmp_path, env=env, capture_output=True, text=True)
    assert proc.returncode == code
    assert ("已经在运行" if code == 0 else "旧版") in proc.stdout


def test_windows_web_preflight_verifies_windows_deployment_without_starting_witd(monkeypatch):
    from WIT_commissioning.common import witd_launcher

    script = (ROOT / "WIT_web/Wit_Rebot_start_windows.ps1").read_text(encoding="utf-8")
    assert "--serve" not in script
    preflight = script.split("$check = @'\n", 1)[1].split("\n'@", 1)[0]
    calls = []
    monkeypatch.setattr(witd_launcher, "active_profile", lambda: {"product": "WIT_REBOT_HT_V1"})
    monkeypatch.setattr(witd_launcher, "verify_witd", calls.append)
    exec(preflight, {})
    assert calls == ["build/wit-rebot-ht-windows/bin/witd.exe"]
    monkeypatch.setattr(witd_launcher, "active_profile", lambda: {"product": "DM_REBOT_V1"})
    with pytest.raises(SystemExit, match="WIT_REBOT_HT"):
        exec(preflight, {})
    assert len(calls) == 1


def test_missing_deployment_never_uses_another_binary(tmp_path, monkeypatch):
    from WIT_commissioning.common import witd_launcher

    monkeypatch.setattr(witd_launcher, "PROJECT_ROOT", tmp_path)
    fallback = tmp_path / "build/WIT_runtime/witd"
    fallback.parent.mkdir(parents=True)
    fallback.touch()
    monkeypatch.setattr(witd_launcher, "active_file",
                        lambda key: (None, {"runtime": {"executable": "build/selected/witd"}}))
    with pytest.raises(FileNotFoundError, match="selected"):
        witd_launcher.find_witd()


def test_stale_cmake_paths_are_selectively_reset(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    from tools.build_runtime import stale_library_entries

    cache = tmp_path / "CMakeCache.txt"
    cache.write_text("pinocchio_DIR:PATH=/old/cmeel.prefix/lib/cmake/pinocchio\n"
                     "Boost_INCLUDE_DIR:PATH=/new/cmeel.prefix/include\n"
                     "CMAKE_PREFIX_PATH:UNINITIALIZED=/new/cmeel.prefix;/opt/ros/humble\n"
                     "WIT_DEFAULT_URDF_PATH:FILEPATH=/robot.urdf\n")
    assert stale_library_entries(cache, Path("/new/cmeel.prefix")) == ["-Upinocchio_DIR"]
