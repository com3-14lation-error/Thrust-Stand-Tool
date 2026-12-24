# Checks that an actual, working Python 3.11 x64 executable starts correctly.
import sys
import struct
import venv
if sys.version_info[:2] != (3, 11) or struct.calcsize("P") != 8:
    print(f"INCOMPATIBLE: Python {sys.version.split()[0]} / {struct.calcsize('P')*8} bit")
    sys.exit(3)
print("PUSHPAK_PYTHON_RUNTIME_OK", sys.executable, flush=True)
