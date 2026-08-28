import sys
from pathlib import Path

# bindings/python/tests/conftest.py -> parents[1] = bindings/python, [2] = bindings
BINDINGS_DIR = Path(__file__).resolve().parents[2]
PACKAGE_DIR = Path(__file__).resolve().parents[1]

for p in (str(BINDINGS_DIR), str(PACKAGE_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)
