"""Type parsing, against preprocessed input."""
import pytest

from gen import parse


def structs(src):
    return {s.name: s for s in parse.parse_preprocessed(src).structs}


def test_parses_a_simple_struct():
    s = structs("typedef struct b3Vec3 { float x; float y; float z; } b3Vec3;")["b3Vec3"]
    assert [(f.type, f.name) for f in s.fields] == [
        ("float", "x"), ("float", "y"), ("float", "z")]


def test_parses_a_multi_declarator_field():
    s = structs("typedef struct b3P { double x, y, z; } b3P;")["b3P"]
    assert [f.name for f in s.fields] == ["x", "y", "z"]
    assert all(f.type == "double" for f in s.fields)


def test_parses_a_literal_array_extent():
    s = structs("typedef struct b3Hull { b3Vec3 points[128]; } b3Hull;")["b3Hull"]
    assert s.fields[0].count == 128


def test_a_non_literal_array_extent_is_fatal():
    """Raw headers write `points[B3_MAX_HULL_VERTICES]`. Silently treating that
    as a 1-element array would make the struct 127 elements too small."""
    with pytest.raises(parse.ParseError) as e:
        parse.parse_preprocessed(
            "typedef struct b3Hull { b3Vec3 points[B3_MAX_HULL_VERTICES]; } b3Hull;")
    assert "preprocessed" in str(e.value)


def test_parses_a_bitfield():
    s = structs("typedef struct b3N { uint32_t axis : 2; uint32_t count : 30; } b3N;")["b3N"]
    assert [(f.name, f.bits) for f in s.fields] == [("axis", 2), ("count", 30)]


def test_parses_an_anonymous_union():
    src = ("typedef struct b3T { b3AABB aabb; union { uint64_t userData; "
           "int children; }; uint16_t height; } b3T;")
    all_structs = structs(src)
    outer = all_structs["b3T"]
    assert [f.name for f in outer.fields] == ["aabb", "_anon0", "height"]
    assert outer.fields[1].anonymous
    inner = all_structs["b3T_union0"]
    assert inner.is_union
    assert [f.name for f in inner.fields] == ["userData", "children"]


def test_enum_with_expression_values():
    src = ("typedef enum b3F { b3_a = 0x01, b3_b = 0x02, b3_c = 0x04, "
           "b3_all = b3_a | b3_b | b3_c } b3F;")
    e = parse.parse_preprocessed(src).enums[0]
    assert [(v.name, v.value) for v in e.values] == [
        ("b3_a", 1), ("b3_b", 2), ("b3_c", 4), ("b3_all", 7)]


def test_typedef_alias_is_recorded():
    mod = parse.parse_preprocessed("typedef b3Vec3 b3Pos;")
    assert mod.aliases["b3Pos"] == "b3Vec3"


def test_opaque_typedef_is_recorded():
    mod = parse.parse_preprocessed("typedef struct b3Recording b3Recording;")
    assert "b3Recording" in mod.opaque


def test_callback_typedef():
    mod = parse.parse_preprocessed(
        "typedef bool b3OverlapResultFcn( b3ShapeId shapeId, void* context );")
    c = mod.callbacks[0]
    assert (c.name, c.ret) == ("b3OverlapResultFcn", "bool")
    assert [p.name for p in c.params] == ["shapeId", "context"]


# --- against the real, preprocessed headers -------------------------------

@pytest.fixture(scope="module")
def mod():
    return parse.parse_module()


def test_core_types_are_present(mod):
    names = {s.name for s in mod.structs}
    for expected in ("b3Vec3", "b3Quat", "b3Transform", "b3Capsule",
                     "b3BodySnapshot", "b3Version"):
        assert expected in names, expected
    assert {e.name for e in mod.enums} >= {"b3BodyType"}
    assert {c.name for c in mod.callbacks} >= {"b3OverlapResultFcn", "b3CastResultFcn"}


def test_b3vec3_is_three_floats(mod):
    v = {s.name: s for s in mod.structs}["b3Vec3"]
    assert [f.type for f in v.fields] == ["float"] * 3


def test_b3pos_is_an_alias_of_b3vec3_in_a_single_precision_build(mod):
    """b3Pos is NOT unconditionally three doubles.

    math_functions.h:70-95 defines it two ways. Under BOX3D_DOUBLE_PRECISION it
    is a struct of three doubles; otherwise -- the default, since the CMake
    option is OFF -- it is `typedef b3Vec3 b3Pos;`, three floats.

    Reading :74-77 without the #if guarding it on :70 gives the wrong answer,
    which is why this parses preprocessed output instead of raw text.
    """
    assert mod.double_precision is False
    assert mod.aliases["b3Pos"] == "b3Vec3"
    assert mod.aliases["b3WorldTransform"] == "b3Transform"
    assert "b3Pos" not in {s.name for s in mod.structs}


def test_b3pos_becomes_a_distinct_struct_in_large_world_mode():
    """The other branch of the same #if, so the ABI difference is pinned."""
    dp = parse.parse_module(double_precision=True)
    by_name = {s.name: s for s in dp.structs}
    assert "b3Pos" in by_name
    assert [f.type for f in by_name["b3Pos"].fields] == ["double"] * 3
    assert "b3Pos" not in dp.aliases


def test_b3quat_is_xyzw_not_wxyz(mod):
    """Box3D matches Warp and is the OPPOSITE of Blender's wxyz. NewtonLab's
    existing swizzle therefore applies verbatim."""
    q = {s.name: s for s in mod.structs}["b3Quat"]
    assert [f.name for f in q.fields] == ["v", "s"]
    assert q.fields[0].type == "b3Vec3"


def test_no_struct_parsed_with_zero_fields(mod):
    empty = [s.name for s in mod.structs if not s.fields]
    assert empty == [], f"parsed with no fields: {empty}"


def test_inline_functions_are_collected_across_all_three_macros(mod):
    """B3_INLINE, B3_FORCE_INLINE and B3_ID_INLINE all reduce to `static
    inline` after preprocessing, so one rule catches all three."""
    assert len(mod.inline_names) > 50
    for expected in ("b3MinInt", "b3StoreBodyId", "b3LoadWorldId"):
        assert expected in mod.inline_names, expected


def test_inline_and_exported_sets_are_disjoint(mod):
    exported = {f.name for f in mod.functions}
    assert not (exported & set(mod.inline_names))
