"""Standing audit of the public API surface.

These began as a one-off sweep for defects of the same class as
b3World_DumpShapeBounds -- declared B3_API at box3d.h:240 with no definition
anywhere in src/, so no build exported it and any caller got an unresolved
symbol. Keeping them as tests means the sweep runs on every change instead of
only when someone thinks to look.
"""
import re
import subprocess
from pathlib import Path

import pytest

from gen import headers, parse

from box3d import _ffi, _loader

REPO = Path(__file__).resolve().parents[3]


@pytest.fixture(scope="module")
def mod():
    return parse.parse_module()


def test_every_declared_function_resolves_in_the_library():
    """The DumpShapeBounds class: declared but not actually there.

    Only b3InternalAssert may be absent, and only because it is compiled under
    !NDEBUG (base.h:131).
    """
    missing = set(_ffi.bind_all(_loader.load()))
    assert missing <= set(_ffi.EXPECTED_MISSING), (
        f"declared but unresolvable: {sorted(missing - set(_ffi.EXPECTED_MISSING))}")


def test_nothing_is_exported_that_is_not_declared(mod):
    """API leakage: an internal symbol escaping into the public export table."""
    dll = REPO / "build" / "shared-gnu" / "bin" / "libbox3d.dll"
    if not dll.exists():
        pytest.skip("GNU shared build not present")
    objdump = Path(r"C:\msys64\ucrt64\bin\objdump.exe")
    if not objdump.exists():
        pytest.skip("objdump not available")

    out = subprocess.run([str(objdump), "-p", str(dll)],
                         capture_output=True, text=True).stdout
    tail = out.split("Export Address Table")[-1]
    exported = set(re.findall(r"\b(b3[A-Za-z]\w*)\b", tail))
    declared = {f.name for f in mod.functions}
    assert exported - declared == set()


def test_every_create_path_def_has_a_default_constructor(mod):
    """A def passed to a create function must have a b3Default*Def().

    b3HeightFieldDef used to be the exception, and its `scale` field made that
    unsafe: the header states every component must be positive, nothing checked
    it, and a zeroed scale multiplies every AABB bound and vertex by zero --
    collapsing the field onto the origin with no other symptom.
    """
    fns = {f.name for f in mod.functions}
    consumed = set()
    for f in mod.functions:
        for p in f.params:
            base = p.type.replace("const", "").replace("*", "").strip()
            if base.endswith("Def"):
                consumed.add(base)

    # These are safe zero-initialised: arrays plus counts, where zero reads
    # correctly as "empty".
    safe_zeroed = {"b3CompoundDef", "b3MeshDef"}

    missing = sorted(d for d in consumed
                     if d not in safe_zeroed and f"b3Default{d[2:]}" not in fns)
    assert missing == [], f"create-path defs with no default constructor: {missing}"


def test_the_height_field_default_satisfies_its_own_documented_invariant():
    d = _loader.load()
    _ffi.bind_all(d)
    d.b3DefaultHeightFieldDef.restype = _ffi.b3HeightFieldDef
    scale = d.b3DefaultHeightFieldDef().scale
    assert (scale.x, scale.y, scale.z) == (1.0, 1.0, 1.0)


def test_doc_references_point_at_symbols_that_exist(mod):
    """@see / @ref naming something that was renamed or removed."""
    known = ({f.name for f in mod.functions} | {s.name for s in mod.structs}
             | {e.name for e in mod.enums} | {c.name for c in mod.callbacks}
             | set(mod.opaque) | set(mod.aliases) | set(mod.inline_names))
    for e in mod.enums:
        known |= {v.name for v in e.values}

    bad = []
    for h in headers.HEADER_NAMES:
        for i, line in enumerate(headers.read_header(h).splitlines(), 1):
            for m in re.finditer(r"@(?:see|ref)\s+(b3\w+)(?:::\w+)?", line):
                if m.group(1) not in known:
                    bad.append(f"{h}:{i} -> {m.group(1)}")
    assert bad == [], "documentation references that do not exist:\n  " + "\n  ".join(bad)


def test_documented_parameters_exist(mod):
    """@param naming a parameter the function does not have."""
    bad = []
    for f in mod.functions:
        if not f.doc:
            continue
        names = {p.name for p in f.params}
        for m in re.finditer(r"@param(?:\[\w+\])?\s+(\w+)", f.doc):
            if m.group(1) not in names:
                bad.append(f"{f.name}: @param {m.group(1)!r} not in {sorted(names)}")
    assert bad == [], "\n  ".join(bad)


def test_no_return_documented_on_a_void_function(mod):
    bad = [f.name for f in mod.functions
           if f.ret == "void" and re.search(r"@returns?\b", f.doc or "")]
    assert bad == []
