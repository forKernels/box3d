"""Coverage: every exported symbol is bound, and every gap is named.

"Complete" means every EXPORTED symbol. Two categories are legitimately not
reachable and are listed rather than quietly absent, because an unlisted gap is
indistinguishable from a bug.
"""
import pytest

from gen import headers, parse, scan

from box3d import _ffi


def test_binding_count_matches_the_headers():
    """The generator's count, the raw-header scanner's count, and the emitted
    bindings must all agree. Three independent paths to the same number."""
    scanned = sum(scan.count_api_tokens(headers.read_header(n))
                  for n in headers.HEADER_NAMES)
    assert scanned == 587
    assert len(_ffi.EXPORTED_NAMES) == 587
    assert len(_ffi.PROTOTYPES) == 587


def test_every_parsed_function_has_a_prototype():
    mod = parse.parse_module()
    assert {f.name for f in mod.functions} == set(_ffi.PROTOTYPES)


def test_no_duplicate_exported_names():
    assert len(set(_ffi.EXPORTED_NAMES)) == len(_ffi.EXPORTED_NAMES)


# --- the named gaps -------------------------------------------------------

def test_inline_exclusions_are_listed_not_hidden():
    """B3_INLINE, B3_FORCE_INLINE and B3_ID_INLINE all become `static inline`,
    which emits no linkable symbol. ctypes cannot reach these at any effort."""
    assert len(_ffi.EXCLUDED_INLINE) > 100
    assert not (set(_ffi.EXCLUDED_INLINE) & set(_ffi.EXPORTED_NAMES))
    for expected in ("b3MinInt", "b3StoreBodyId", "b3LoadWorldId"):
        assert expected in _ffi.EXCLUDED_INLINE, expected


def test_conditional_names_are_documented():
    """b3InternalAssert is compiled only when !NDEBUG (base.h:131), so a
    Release library legitimately does not export it."""
    assert "b3InternalAssert" in _ffi.CONDITIONAL_NAMES
    assert "b3InternalAssert" in _ffi.PROTOTYPES


def test_the_upstream_unimplemented_declaration_is_now_fixed():
    """b3World_DumpShapeBounds was declared B3_API at box3d.h:240 with no
    definition anywhere in src/ -- its sibling b3World_DumpMemoryStats is at
    physics_world.c:2330 -- so no upstream build exported it and any caller got
    an unresolved symbol.

    This fork implements it, so the unimplemented list is empty. If upstream
    ever adds another declaration without a definition, this fails and it goes
    in the list.
    """
    assert _ffi.UNIMPLEMENTED_NAMES == ()
    assert "b3World_DumpShapeBounds" in _ffi.PROTOTYPES


def test_expected_missing_is_the_union_of_both():
    assert set(_ffi.EXPECTED_MISSING) == (
        set(_ffi.CONDITIONAL_NAMES) | set(_ffi.UNIMPLEMENTED_NAMES))


# --- the API this fork exists for ----------------------------------------

def test_coupling_api_is_bound():
    for name in ("b3Body_GetSnapshots", "b3Body_ApplyImpulses",
                 "b3Shape_GetGeometries", "b3Shape_GetClosestPoints"):
        assert name in _ffi.PROTOTYPES, name


def test_documentation_survived_generation():
    documented = sum(1 for n in _ffi.EXPORTED_NAMES if n in _ffi.DOCS)
    assert documented > 0.9 * len(_ffi.EXPORTED_NAMES), (
        f"only {documented}/{len(_ffi.EXPORTED_NAMES)} carry documentation")


def test_structs_enums_and_callbacks_are_emitted():
    mod = parse.parse_module()
    for s in mod.structs:
        assert hasattr(_ffi, s.name), f"struct {s.name} not emitted"
    for e in mod.enums:
        for v in e.values:
            assert hasattr(_ffi, v.name), f"enumerator {v.name} not emitted"
    for c in mod.callbacks:
        assert hasattr(_ffi, c.name), f"callback {c.name} not emitted"


@pytest.mark.parametrize("name", ["b3Vec3", "b3Quat", "b3Transform",
                                  "b3BodySnapshot", "b3WorldDef", "b3BodyDef"])
def test_core_structs_exist(name):
    assert hasattr(_ffi, name)
