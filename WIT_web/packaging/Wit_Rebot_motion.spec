# Freeze only the bootstrap. The installed interpreter owns the application,
# its compiled dependencies, the model and the persistent HT configuration.
from pathlib import Path

a = Analysis(
    [str(Path(SPECPATH) / "start_installed.py")],
    binaries=[],
    datas=[],
    hiddenimports=[],
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="WTZN Motion Studio",
    console=False,
    upx=False,
)
