"""Locating and reading Box3D's public headers."""
from pathlib import Path

# bindings/gen/headers.py -> parents[2] is the repository root
REPO_ROOT = Path(__file__).resolve().parents[2]
INCLUDE_DIR = REPO_ROOT / "include" / "box3d"

HEADER_NAMES = [
    "base.h",
    "box3d.h",
    "collision.h",
    "config.h",
    "constants.h",
    "id.h",
    "math_functions.h",
    "types.h",
]


def header_path(name: str) -> Path:
    return INCLUDE_DIR / name


def read_header(name: str) -> str:
    return header_path(name).read_text(encoding="utf-8")
