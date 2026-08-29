"""Finding, loading and validating the Box3D shared library."""
import ctypes
import os
import platform
import sys
from pathlib import Path

from . import _ffi

_BIN = Path(__file__).parent / "_bin"

#: Present in forKernels/box3d, absent from every upstream build.
#:
#: Provenance is decided by CAPABILITY, not by version. b3GetVersion() is
#: hardcoded in src/core.c and reports the same value for the fork and for
#: upstream, so a version check cannot tell them apart; it would pass a stock
#: library that then fails on the first coupling call. Checking for the
#: coupling API tests what the binary can actually do.
FORK_SYMBOLS = (
    "b3Body_GetSnapshots",
    "b3Body_ApplyImpulses",
    "b3Shape_GetGeometries",
    "b3Shape_GetClosestPoints",
)


class ProvenanceError(RuntimeError):
    """The loaded library is not the one these bindings were generated for."""


class PrecisionMismatch(RuntimeError):
    """The library's precision differs from the bindings' -- the ABI differs."""


def _abi_dir() -> str:
    """Which Windows ABI to prefer.

    MSVC is the default: a MinGW-built box3d.dll imports libgcc_s_seh-1.dll,
    which is not present on a stock Windows machine, so it cannot be shipped in
    a wheel without also shipping the MinGW runtime. The gnu build exists for
    gfortran-linked consumers that would otherwise trip over _fltused.
    """
    return os.environ.get("BOX3D_ABI", "msvc")


def library_path() -> Path:
    """Where the bundled library is expected to be.

    BOX3D_LIBRARY overrides it entirely, which is how a source checkout or a
    debug build gets used without reinstalling.
    """
    override = os.environ.get("BOX3D_LIBRARY")
    if override:
        return Path(override)

    system = platform.system()
    if system == "Windows":
        return _BIN / _abi_dir() / "box3d.dll"
    if system == "Darwin":
        return _BIN / "libbox3d.dylib"
    return _BIN / "libbox3d.so"


def load(path=None) -> ctypes.CDLL:
    p = Path(path) if path else library_path()
    if not p.exists():
        raise FileNotFoundError(
            f"Box3D library not found at {p}.\n"
            f"An installed wheel bundles it. From a source checkout, build it with "
            f"bindings/build_shared.sh, or set BOX3D_LIBRARY to an existing library.")

    # A dependent DLL beside the library must be findable. Windows will not
    # search the library's own directory unless told to.
    if sys.platform == "win32" and hasattr(os, "add_dll_directory"):
        try:
            os.add_dll_directory(str(p.parent.resolve()))
        except OSError:
            pass
    return ctypes.CDLL(str(p))


def check_provenance(lib) -> None:
    """Raise unless `lib` is the forKernels fork."""
    missing = []
    for name in FORK_SYMBOLS:
        try:
            getattr(lib, name)
        except AttributeError:
            missing.append(name)
    if missing:
        raise ProvenanceError(
            f"The loaded Box3D library is missing {len(missing)} of the "
            f"{len(FORK_SYMBOLS)} coupling symbols: {', '.join(missing)}.\n"
            f"This is a stock upstream Box3D build, not the forKernels fork. Its "
            f"version reports the same value as the fork's, so the version is no "
            f"guide -- the coupling API is what distinguishes them.\n"
            f"Loaded from: {library_path()}\n"
            f"Fix: reinstall the box3d wheel, or point BOX3D_LIBRARY at a fork build.")


def check_precision(lib) -> None:
    """Raise if the library's precision differs from what was generated.

    BOX3D_DOUBLE_PRECISION changes b3Pos from an alias of b3Vec3 (3 floats) to
    a struct of 3 doubles, so every position in every struct moves. Mismatched,
    nothing raises -- coordinates simply come back as noise.
    """
    try:
        fn = lib.b3IsDoublePrecision
    except AttributeError:
        return
    fn.restype = ctypes.c_bool
    actual = bool(fn())
    if actual != _ffi.GENERATED_FOR_DOUBLE_PRECISION:
        raise PrecisionMismatch(
            f"The library was built with double precision={actual}, but these "
            f"bindings were generated for double precision="
            f"{_ffi.GENERATED_FOR_DOUBLE_PRECISION}. The ABI differs: b3Pos is "
            f"3 doubles in one and 3 floats in the other, so every position "
            f"would be misread.\n"
            f"Fix: regenerate with "
            f"`python -m gen --backend python-ctypes --out box3d/_ffi.py"
            f"{' --double-precision' if actual else ''}`, or load a library "
            f"built the other way.")


def check_symbols(missing) -> None:
    """Raise if anything is missing beyond the known-absent set."""
    unexpected = [n for n in missing if n not in _ffi.EXPECTED_MISSING]
    if unexpected:
        raise ProvenanceError(
            f"{len(unexpected)} exported symbol(s) did not resolve and are not "
            f"in the expected-missing set: {unexpected[:10]}\n"
            f"Loaded from: {library_path()}\n"
            f"This usually means the library and the generated bindings came "
            f"from different versions of the headers. Regenerate the bindings.")


def version(lib) -> tuple:
    """(major, minor, revision), read from the library rather than assumed."""
    fn = lib.b3GetVersion
    fn.restype = _ffi.b3Version
    v = fn()
    return (v.major, v.minor, v.revision)


def open_library(path=None):
    """Load, bind and validate. Returns (lib, missing)."""
    lib = load(path)
    missing = _ffi.bind_all(lib)
    check_provenance(lib)
    check_precision(lib)
    check_symbols(missing)
    return lib, missing
