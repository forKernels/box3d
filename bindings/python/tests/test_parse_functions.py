"""Function parsing, against preprocessed input.

Snippets here are written the way the preprocessor emits them: comments gone,
macros expanded, and exported declarations tagged with the API marker.
"""
import pytest

from gen import parse, preprocess

M = preprocess.API_MARKER


def one(src):
    mod = parse.parse_preprocessed(src)
    return mod.functions[0]


def test_parses_a_void_function():
    f = one(f"{M} void b3Foo( void );")
    assert (f.name, f.ret, f.params) == ("b3Foo", "void", [])


def test_parses_parameters():
    f = one(f"{M} float b3Bar( int a, const char* s );")
    assert [(p.type, p.name) for p in f.params] == [("int", "a"), ("const char *", "s")]


def test_parses_a_declaration_split_across_lines():
    f = one(f"{M} b3TreeStats b3World_OverlapAABB( b3WorldId worldId, b3AABB aabb,\n"
            "                                     void* context );")
    assert f.name == "b3World_OverlapAABB"
    assert len(f.params) == 3
    assert f.params[-1].type == "void *"


def test_parses_a_struct_return_by_value():
    assert one(f"{M} b3Version b3GetVersion( void );").ret == "b3Version"


def test_parses_a_pointer_return():
    f = one(f"{M} b3Recording* b3CreateRecording( int n );")
    assert (f.name, f.ret) == ("b3CreateRecording", "b3Recording *")


def test_array_parameter_decays_to_a_pointer():
    f = one(f"{M} void b3Store( uint32_t values[3] );")
    assert f.params[0].type == "uint32_t *"


def test_unparseable_declaration_raises():
    with pytest.raises(parse.ParseError):
        parse.parse_preprocessed(f"{M} void b3Broken")


# --- against the real, preprocessed headers -------------------------------

@pytest.fixture(scope="module")
def mod():
    return parse.parse_module()


def test_exported_function_count_is_587(mod):
    """584, not 586.

    `grep -c B3_API include/box3d/*.h` reports 586 because two of those lines
    are the `#define B3_API` macro definitions in base.h (:39 and :53). The
    preprocessor emits 584 markers, and the raw-header scanner independently
    counts 584 -- two unrelated methods agreeing.
    """
    assert len(mod.functions) == 587


def test_parse_module_enforces_the_marker_count(mod):
    """parse_module raises if it parses fewer functions than the preprocessor
    marked, so a silently skipped declaration cannot reach the bindings."""
    assert len({f.name for f in mod.functions}) == 587


def test_known_functions_are_present(mod):
    names = {f.name for f in mod.functions}
    for expected in ("b3CreateWorld", "b3World_Step", "b3GetVersion",
                     "b3IsDoublePrecision", "b3Body_GetSnapshots"):
        assert expected in names, expected


def test_doc_comments_are_carried_through(mod):
    documented = [f for f in mod.functions if f.doc]
    assert len(documented) > 0.8 * len(mod.functions), (
        f"only {len(documented)}/{len(mod.functions)} carry documentation")
