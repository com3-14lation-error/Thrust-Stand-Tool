# Verifies packages independently of the GUI or connected hardware.
import importlib
for module in ('serial', 'PyQt6', 'pyqtgraph'):
    importlib.import_module(module)
print('PUSHPAK_GUI_DEPS_OK', flush=True)
