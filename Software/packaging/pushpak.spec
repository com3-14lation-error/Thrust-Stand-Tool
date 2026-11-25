# PyInstaller build recipe for "Pushpak Thrust Stand.exe" (one file, no console).
# Build with build_exe.bat in the Resources folder.
from pathlib import Path

ROOT = Path(SPECPATH).parent

a = Analysis(
    [str(ROOT / 'pushpak_motor_test_gui_final_voltagefix.py')],
    pathex=[str(ROOT)],
    datas=[(str(ROOT / 'packaging' / 'pushpak.png'), '.')],
    # Imported inside functions; listed so the DAQ always works in the .exe.
    hiddenimports=['gsv86lib', 'gsv_frame_decoder', 'PyQt6.QtSvg'],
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
    name='Pushpak Thrust Stand',
    icon=str(ROOT / 'packaging' / 'pushpak.png'),
    console=False,
    upx=False,
    runtime_tmpdir=None,
)
