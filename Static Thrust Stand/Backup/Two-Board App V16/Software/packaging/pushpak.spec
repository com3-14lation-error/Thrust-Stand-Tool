# PyInstaller build recipe for "Pushpak Static Thrust Stand.exe" (one file, no console).
# Build with build_exe.bat in the Software folder.
from pathlib import Path

ROOT = Path(SPECPATH).parent

a = Analysis(
    [str(ROOT / 'static_thrust_stand_gui.py')],
    pathex=[str(ROOT)],
    datas=[(str(ROOT / 'packaging' / 'pushpak.png'), '.')],
    hiddenimports=['PyQt6.QtSvg'],
    excludes=['tkinter', 'matplotlib', 'IPython', 'pytest', 'PyQt5', 'PySide2', 'PySide6'],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name='Pushpak Static Thrust Stand',
    icon=str(ROOT / 'packaging' / 'pushpak.png'),
    console=False,
    upx=False,
    runtime_tmpdir=None,
)
