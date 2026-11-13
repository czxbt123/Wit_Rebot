from pathlib import Path
from PyInstaller.utils.hooks import collect_all

project_root = Path.cwd()
monorepo_root = project_root.parent
wit_core_root = monorepo_root / "WIT_core"
robot_profile = monorepo_root / "configs" / "robots" / "wit_rebot_v1.yaml"
motor_defaults = monorepo_root / "configs" / "controllers" / "motor_defaults.yaml"
calibration = monorepo_root / "configs" / "calibrations" / "development_arm.yaml"
robot_description = monorepo_root / "WIT_description"
webview_datas, webview_binaries, webview_hiddenimports = collect_all("webview")

a = Analysis(
    [str(project_root / "launcher.py")],
    pathex=[str(project_root), str(wit_core_root)],
    binaries=[*webview_binaries],
    datas=[
        (str(project_root / "static"), "static"),
        (str(robot_description), "WIT_description"),
        (str(robot_profile), "wit_core/config"),
        (str(motor_defaults), "wit_core/config"),
        (str(calibration), "wit_core/config"),
        (str(wit_core_root / "wit_core" / "resources" / "wit_object_dictionary.json"), "wit_core/resources"),
        (str(wit_core_root / "wit_core" / "resources" / "wit_object_safety.yaml"), "wit_core/resources"),
        *webview_datas,
    ],
    hiddenimports=["uvicorn.logging", "uvicorn.loops.auto", "uvicorn.protocols.http.auto", "uvicorn.protocols.websockets.auto", "uvicorn.lifespan.on", *webview_hiddenimports],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="WTZN Motion Studio",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    console=False,
)

