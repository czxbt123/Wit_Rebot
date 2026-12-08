from pathlib import Path
from xml.etree import ElementTree as ET
from PyInstaller.utils.hooks import collect_all

project_root = Path.cwd()
monorepo_root = project_root.parent
wit_core_root = monorepo_root / "WIT_core"
robot_profile = monorepo_root / "configs" / "robots" / "Wit_Rebot_HT_v1.yaml"
calibration = monorepo_root / "configs" / "calibrations" / "Wit_Rebot_HT_arm.yaml"
robot_description = monorepo_root / "WIT_description"
robot_urdf = robot_description / "urdf" / "Wit_Rebot_HT.urdf"
robot_meshes = {Path(mesh.attrib["filename"].removeprefix("package://wit_description_ros/"))
                for mesh in ET.parse(robot_urdf).iter("mesh")}
webview_datas, webview_binaries, webview_hiddenimports = collect_all("webview")

a = Analysis(
    [str(project_root / "Wit_Rebot_launcher.py")],
    pathex=[str(project_root), str(wit_core_root)],
    binaries=[*webview_binaries],
    datas=[
        (str(project_root / "static"), "static"),
        (str(robot_urdf), "WIT_description/urdf"),
        *((str(robot_description / mesh), str(Path("WIT_description") / mesh.parent))
          for mesh in sorted(robot_meshes)),
        (str(robot_profile), "wit_core/config"),
        (str(calibration), "wit_core/config"),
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

