"""Struct layout parity against the compiler.

This is the gate. A ctypes layout that disagrees with C corrupts memory; it
does not raise. Box3D over-aligns some types (B3_ALIGN_AS), nests anonymous
unions, and uses bitfields, so a layout derived by reading headers is a guess.
The probe reports what the compiler actually did, and these tests require the
generated bindings to match it exactly.

Nothing downstream is trustworthy until this file passes.
"""
import ctypes
import json
from pathlib import Path

import pytest

from box3d import _ffi

ABI_JSON = Path(__file__).resolve().parents[2] / "abi" / "abi.json"

_REGEN = """\
{path} is missing or stale. Rebuild it:

  cd <repo>
  python -m gen --backend abi-probe --out bindings/abi/abi_probe.c   # from bindings/
  cmake -S . -B build/abi -G "MinGW Makefiles" -DBOX3D_BINDINGS=ON \\
        -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF -DCMAKE_BUILD_TYPE=Release
  cmake --build build/abi --target abi_probe
  ./build/abi/bin/abi_probe.exe > bindings/abi/abi.json
"""


@pytest.fixture(scope="module")
def abi():
    if not ABI_JSON.exists():
        pytest.fail(_REGEN.format(path=ABI_JSON))
    return json.loads(ABI_JSON.read_text())


# --- configuration parity -------------------------------------------------

def test_probe_and_bindings_agree_on_precision(abi):
    """A precision mismatch scrambles every position, so it must fail loudly
    here rather than silently at runtime."""
    assert abi["config"]["double_precision"] == _ffi.GENERATED_FOR_DOUBLE_PRECISION


def test_compile_time_and_runtime_precision_agree(abi):
    assert abi["config"]["double_precision"] == abi["config"]["runtime_double_precision"]


def test_b3pos_is_twelve_bytes_in_a_single_precision_build(abi):
    """b3Pos is `typedef b3Vec3 b3Pos` unless BOX3D_DOUBLE_PRECISION is set.

    An earlier draft of the design asserted it was three doubles (24 bytes)
    unconditionally, from reading math_functions.h:74-77 without the #if on
    :70. The compiler settles it.
    """
    if abi["config"]["double_precision"]:
        assert abi["config"]["sizeof_b3Pos"] == 24
    else:
        assert abi["config"]["sizeof_b3Pos"] == 12
        assert abi["config"]["sizeof_b3Pos"] == abi["config"]["sizeof_b3Vec3"]
        # ... and the two transform types are then the SAME type.
        assert abi["config"]["sizeof_b3WorldTransform"] == abi["config"]["sizeof_b3Transform"]


# --- the layout gate ------------------------------------------------------

def test_every_probed_struct_exists_in_the_bindings(abi):
    missing = [n for n in abi["structs"] if not hasattr(_ffi, n)]
    assert missing == [], f"probed by C but not generated: {missing}"


def test_every_struct_size_matches(abi):
    wrong = []
    for name, spec in abi["structs"].items():
        cls = getattr(_ffi, name, None)
        if cls is None:
            continue
        actual = ctypes.sizeof(cls)
        if actual != spec["size"]:
            wrong.append(f"{name}: ctypes {actual} != C {spec['size']}")
    assert wrong == [], "size mismatch:\n  " + "\n  ".join(wrong)


def test_every_struct_alignment_matches(abi):
    wrong = []
    for name, spec in abi["structs"].items():
        cls = getattr(_ffi, name, None)
        if cls is None:
            continue
        actual = ctypes.alignment(cls)
        if actual != spec["align"]:
            wrong.append(f"{name}: ctypes {actual} != C {spec['align']}")
    assert wrong == [], "alignment mismatch:\n  " + "\n  ".join(wrong)


def test_every_field_offset_matches(abi):
    """Includes anonymous-union members.

    C exposes those on the enclosing struct and ctypes' _anonymous_ does the
    same, so both sides address them by the same name and the offsets are
    directly comparable.
    """
    wrong = []
    for name, spec in abi["structs"].items():
        cls = getattr(_ffi, name, None)
        if cls is None:
            continue
        for field, offset in spec["fields"].items():
            if offset is None:
                continue          # bitfield: offsetof is not legal C
            attr = getattr(cls, field, None)
            if attr is None:
                wrong.append(f"{name}.{field}: present in C, missing from ctypes")
                continue
            if attr.offset != offset:
                wrong.append(f"{name}.{field}: ctypes {attr.offset} != C {offset}")
    assert wrong == [], "offset mismatch:\n  " + "\n  ".join(wrong)


def test_bitfields_are_verified_through_their_containing_struct(abi):
    """Box3D's only bitfields are in b3MeshNode, inside a NAMED union `data`
    holding NAMED structs `asNode`/`asLeaf` (types.h:2131-2160). They are two
    levels down behind named members, so `offsetof( b3MeshNode, axis )` is not
    valid C and the probe cannot report them directly.

    They are still covered: a mis-declared bitfield changes the size of
    b3MeshNode, which the probe does measure. This asserts that path is real
    rather than assumed.
    """
    spec = abi["structs"]["b3MeshNode"]
    assert ctypes.sizeof(_ffi.b3MeshNode) == spec["size"]
    assert ctypes.alignment(_ffi.b3MeshNode) == spec["align"]

    # And the bitfields really are declared as bitfields on the ctypes side.
    inner = _ffi.b3MeshNode_union0_struct0
    widths = {name: bits for name, _type, bits in inner._fields_}
    assert widths == {"axis": 2, "childOffset": 30}


def test_the_hot_path_struct_matches_exactly(abi):
    """b3BodySnapshot is what every frame of the coupling path moves, so it
    gets its own named check rather than relying on the sweep above."""
    spec = abi["structs"]["b3BodySnapshot"]
    assert ctypes.sizeof(_ffi.b3BodySnapshot) == spec["size"]
    for field, offset in spec["fields"].items():
        assert getattr(_ffi.b3BodySnapshot, field).offset == offset, field
