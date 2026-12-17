"""Offline tests. Never run a window, a hardware service, or a web server."""

import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import Wit_Rebot_launcher as launcher


PACKAGING = Path(__file__).resolve().parents[1] / "packaging"
launch = runpy.run_path(str(PACKAGING / "start_installed.py"))["launch"]


def test_only_installed_python_bootstrap_is_frozen():
    analysis = Mock(return_value=SimpleNamespace(pure=[], scripts=[], binaries=[], datas=[]))
    runpy.run_path(str(PACKAGING / "Wit_Rebot_motion.spec"), init_globals={
        "SPECPATH": str(PACKAGING), "Analysis": analysis, "PYZ": Mock(), "EXE": Mock(),
    })
    analysis.assert_called_once_with(
        [str(PACKAGING / "start_installed.py")], binaries=[], datas=[], hiddenimports=[]
    )


@pytest.fixture
def checkout(tmp_path):
    repo = tmp_path / "维特 机械臂"
    web = repo / "WIT_web"
    exe = web / "dist" / "WTZN Motion Studio.exe"
    for path in (exe, web / "app.py", web / "Wit_Rebot_launcher.py", repo / "configs/active.yaml"):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
    (web / ".windows").mkdir()
    return web, exe


def test_exe_uses_installed_checkout_not_pyinstaller_temp(checkout, tmp_path, monkeypatch):
    web, exe = checkout
    prefix = tmp_path / "测试 环境"
    prefix.mkdir()
    (prefix / "python.exe").touch()
    (web / ".windows/environment.txt").write_text(f"{prefix}\n", encoding="utf-8-sig")
    monkeypatch.setattr(sys, "_MEIPASS", str(tmp_path / "extracted"), raising=False)
    monkeypatch.setenv("PYTHONPATH", str(tmp_path / "old"))
    run = Mock(return_value=SimpleNamespace(returncode=0))
    monkeypatch.setattr(subprocess, "run", run)
    assert launch(exe, ["--web-only"]) == 0
    args, options = run.call_args
    assert args[0][0] == str(prefix / "python.exe")
    assert args[0][-2:] == [str(web / "Wit_Rebot_launcher.py"), "--web-only"]
    assert options["cwd"] == web
    assert "PYTHONPATH" not in options["env"]
    assert (web / ".windows/desktop.log").is_file()


def test_no_fallback_to_shell_python_or_working_directory(checkout, tmp_path, monkeypatch):
    web, exe = checkout
    monkeypatch.chdir(web)
    monkeypatch.setattr(subprocess, "run", Mock(side_effect=AssertionError))
    with pytest.raises(RuntimeError, match="dist"):
        launch(tmp_path / exe.name, [])
    with pytest.raises(FileNotFoundError, match="setup_windows"):
        launch(exe, [])


@pytest.fixture
def service(monkeypatch):
    monkeypatch.setenv("WTZN_WEB_ONLY", "0")
    monkeypatch.delenv("WTZN_HEADLESS", raising=False)
    status = dict(app_version=launcher.APP_VERSION, ui_build=launcher.UI_BUILD, protocol="WIT_RPC/1",
                  web_only=False, connected=False, motors=[])
    connection = Mock()
    connection.getresponse.return_value = SimpleNamespace(
        status=200, read=lambda limit: json.dumps(status).encode()
    )
    monkeypatch.setattr(launcher, "HTTPConnection", Mock(return_value=connection))
    monkeypatch.setattr(launcher.uvicorn, "Server", Mock(side_effect=AssertionError))
    monkeypatch.setattr(launcher.uvicorn, "run", Mock())
    return status, connection


@pytest.mark.parametrize("changes", [
    {"app_version": "0.7.0"}, {"ui_build": "old"}, {"protocol": "other"},
    {"web_only": True}, {"web_only": 0}, {"motors": None},
])
def test_incompatible_port_is_not_reused_or_bypassed(service, changes):
    status, connection = service
    status.update(changes)
    with pytest.raises(RuntimeError, match="8088"):
        launcher.main([])
    connection.close.assert_called_once()
    launcher.uvicorn.run.assert_not_called()


def test_existing_web_window_does_not_own_server(service, monkeypatch):
    view = Mock()
    monkeypatch.setitem(sys.modules, "webview", view)
    launcher.main([])
    assert view.create_window.call_args.args[1] == "http://127.0.0.1:8088"
    view.start.assert_called_once()
    launcher.uvicorn.run.assert_not_called()


def test_headless_web_only_propagates_to_app_when_no_server(service, monkeypatch):
    _, connection = service
    connection.request.side_effect = ConnectionRefusedError
    monkeypatch.setenv("WTZN_HEADLESS", "1")
    launcher.main(["--web-only"])
    assert os.environ["WTZN_WEB_ONLY"] == "1"
    launcher.uvicorn.run.assert_called_once_with(
        launcher.app, host="127.0.0.1", port=8088, access_log=False
    )


def test_window_failure_stops_only_the_server_it_started(service, monkeypatch):
    _, connection = service
    connection.request.side_effect = ConnectionRefusedError
    server = Mock(started=True, should_exit=False)
    thread = Mock()
    monkeypatch.setattr(launcher.uvicorn, "Server", Mock(return_value=server))
    monkeypatch.setattr(launcher, "threading", SimpleNamespace(Thread=Mock(return_value=thread)))
    view = Mock()
    view.start.side_effect = RuntimeError("WebView2")
    monkeypatch.setitem(sys.modules, "webview", view)
    with pytest.raises(RuntimeError, match="WebView2"):
        launcher.main([])
    assert server.should_exit
    thread.start.assert_called_once()
    thread.join.assert_called_once()
