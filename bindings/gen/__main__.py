"""Box3D binding generator.

    python -m gen --backend <name> --out <path>

Backends read the IR and nothing else, so adding a target language means
adding a backend rather than touching the parser. That is what makes the
planned JavaScript work cheap.
"""
import argparse
import sys
from pathlib import Path

from . import parse
from .backends import abi_probe, ctypes_py, pyi

BACKENDS = {
    "abi-probe": abi_probe.emit,
    "python-ctypes": ctypes_py.emit,
    "pyi": pyi.emit,
}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="gen", description="Box3D binding generator")
    ap.add_argument("--backend", required=True, choices=sorted(BACKENDS))
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--double-precision", action="store_true",
                    help="Generate for a BOX3D_DOUBLE_PRECISION build. This "
                         "changes the ABI and MUST match how the library was built.")
    args = ap.parse_args(argv)

    mod = parse.parse_module(double_precision=args.double_precision)
    text = BACKENDS[args.backend](mod)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text, encoding="utf-8")

    print(f"{args.backend}: wrote {args.out}")
    print(f"  {len(mod.functions)} functions, {len(mod.structs)} structs, "
          f"{len(mod.enums)} enums, {len(mod.callbacks)} callbacks, "
          f"{len(mod.inline_names)} unbindable inline")
    return 0


if __name__ == "__main__":
    sys.exit(main())
