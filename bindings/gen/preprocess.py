"""Run the C preprocessor over Box3D's headers.

Why: the headers use conditional compilation (`b3Pos` is a struct of doubles
under BOX3D_DOUBLE_PRECISION and a typedef alias of b3Vec3 otherwise), macro
array extents (`b3Vec3 points[B3_MAX_HULL_VERTICES]`), macro-guarded
declarations (`b3InternalAssert` only when !NDEBUG), and three different inline
macros. A parser reading the raw text has to reimplement the preprocessor to
get any of that right, and gets it wrong quietly.

Preprocessing hands all of it to the compiler that actually builds the library,
so the generator parses exactly what the compiler sees. This adds no
dependency: building Box3D already requires a C compiler.

Two markers survive preprocessing and make the output self-describing:

  * `BOX3D_EXPORT` is defined on the command line to `__b3_api__`, so every
    exported declaration is tagged. config.h documents this as a supported
    extension point and base.h guards it with #ifndef, so this is using the
    header as intended, not subverting it.
  * `B3_INLINE`, `B3_FORCE_INLINE` and `B3_ID_INLINE` all expand to something
    containing `static inline`, which is precisely the set of functions that
    emit no linkable symbol and therefore cannot be bound.

What preprocessing discards is the `///` documentation. Doc comments are
therefore collected separately from the raw headers -- the compiler is
authoritative about what exists, the source about what it means.
"""
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

from . import headers

#: What BOX3D_EXPORT is defined to, so exported declarations stay identifiable
#: once the preprocessor has run.
API_MARKER = "__b3_api__"

_CANDIDATES = (
    "cc",
    "gcc",
    "clang",
    r"C:\msys64\ucrt64\bin\gcc.exe",
    r"C:\msys64\mingw64\bin\gcc.exe",
)


class PreprocessError(RuntimeError):
    pass


def find_compiler() -> str:
    """Locate a C compiler, honouring BOX3D_CC if set."""
    override = os.environ.get("BOX3D_CC")
    if override:
        if shutil.which(override) or Path(override).exists():
            return override
        raise PreprocessError(f"BOX3D_CC is set to {override!r}, which was not found")
    for cand in _CANDIDATES:
        found = shutil.which(cand)
        if found:
            return found
        if Path(cand).exists():
            return cand
    raise PreprocessError(
        "No C compiler found. Install one, or set BOX3D_CC to its path. "
        f"Tried: {', '.join(_CANDIDATES)}")


#: `# <line> "<file>" <flags>` -- a preprocessor linemarker.
_LINEMARKER = re.compile(r'^#\s+(?P<line>\d+)\s+"(?P<file>[^"]*)"')


def _keep_only_box3d(raw: str) -> str:
    """Drop everything that did not come from Box3D's own headers.

    Box3D includes <stdint.h>, <stdbool.h>, <math.h> and <float.h>, so the
    preprocessed output also carries the platform CRT -- thousands of lines of
    declarations like `_locale_tstruct` that are not part of this API and do
    not parse as one. Linemarkers say which file each region came from, which
    is why this preprocesses WITHOUT -P: -P strips exactly the information
    needed to tell Box3D's declarations from the CRT's.
    """
    include_dir = str(headers.INCLUDE_DIR).replace("\\", "/").lower()
    out, keeping = [], False
    for line in raw.splitlines():
        m = _LINEMARKER.match(line)
        if m:
            f = m.group("file").replace("\\\\", "/").replace("\\", "/").lower()
            keeping = f.startswith(include_dir)
            out.append("")          # keep line count stable-ish, emit nothing
            continue
        out.append(line if keeping else "")
    return "\n".join(out)


def preprocess(double_precision: bool = False, extra_defines=()) -> str:
    """Return the preprocessed text of Box3D's public API.

    `double_precision` MUST match how the library was built. It changes the
    ABI: b3Pos is three doubles when set and a typedef alias of b3Vec3 when
    not, and the default CMake option is OFF.
    """
    cc = find_compiler()
    defines = [f"-DBOX3D_EXPORT={API_MARKER}"]
    if double_precision:
        defines.append("-DBOX3D_DOUBLE_PRECISION")
    defines.extend(f"-D{d}" for d in extra_defines)

    with tempfile.TemporaryDirectory() as tmp:
        umbrella = Path(tmp) / "umbrella.h"
        umbrella.write_text(
            "\n".join(f'#include "box3d/{n}"' for n in headers.HEADER_NAMES) + "\n",
            encoding="utf-8")
        cmd = [cc, "-E", "-x", "c", *defines,
               "-I", str(headers.REPO_ROOT / "include"), str(umbrella)]
        proc = subprocess.run(cmd, capture_output=True, text=True)

    if proc.returncode != 0:
        raise PreprocessError(
            f"preprocessing failed ({cc}, exit {proc.returncode}):\n{proc.stderr.strip()}")

    text = _keep_only_box3d(proc.stdout)
    if API_MARKER not in text:
        raise PreprocessError(
            f"preprocessed output contains no {API_MARKER} markers. Either "
            f"BOX3D_EXPORT was already defined, or the include path is wrong.")
    return text


def marker_count(text: str) -> int:
    return text.count(API_MARKER)
