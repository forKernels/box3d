import pytest

from gen import headers, parse, scan


def test_parses_a_void_function():
    fns = parse.parse_functions("B3_API void b3Foo( void );", "t.h")
    assert len(fns) == 1
    assert fns[0].name == "b3Foo"
    assert fns[0].ret == "void"
    assert fns[0].params == []


def test_parses_parameters():
    fns = parse.parse_functions("B3_API float b3Bar( int a, const char* s );", "t.h")
    assert [(p.type, p.name) for p in fns[0].params] == [("int", "a"), ("const char *", "s")]


def test_parses_a_declaration_split_across_lines():
    src = ("B3_API b3TreeStats b3World_OverlapAABB( b3WorldId worldId, b3AABB aabb,\n"
           "                                       void* context );")
    fns = parse.parse_functions(src, "t.h")
    assert fns[0].name == "b3World_OverlapAABB"
    assert len(fns[0].params) == 3
    assert fns[0].params[-1].type == "void *"


def test_parses_a_struct_return_by_value():
    fns = parse.parse_functions("B3_API b3Version b3GetVersion( void );", "t.h")
    assert fns[0].ret == "b3Version"


def test_parses_a_pointer_return():
    fns = parse.parse_functions("B3_API b3Recording* b3CreateRecording( int n );", "t.h")
    assert fns[0].name == "b3CreateRecording"
    assert fns[0].ret == "b3Recording *"


def test_records_header_and_line():
    fns = parse.parse_functions("\n\nB3_API void b3Foo( void );", "types.h")
    assert fns[0].header == "types.h"
    assert fns[0].line == 3


def test_unparseable_declaration_raises_naming_the_location():
    with pytest.raises(parse.ParseError) as e:
        parse.parse_functions("B3_API void b3Broken", "types.h")
    assert "types.h" in str(e.value)


def test_doxygen_comment_is_attached():
    src = "/// Create a world.\n/// @return the id\nB3_API b3WorldId b3CreateWorld( void );"
    fns = parse.parse_functions(src, "t.h")
    assert "Create a world." in fns[0].doc


@pytest.mark.parametrize("name", headers.HEADER_NAMES)
def test_parser_finds_every_exported_declaration(name):
    """The fail-loud invariant. The most important test in the suite.

    If the parser silently skips a declaration, that symbol vanishes from the
    bindings and nothing else reports it.
    """
    text = headers.read_header(name)
    assert len(parse.parse_functions(text, name)) == scan.count_api_tokens(text)


def test_total_across_all_headers_is_584():
    mod_total = sum(len(parse.parse_functions(headers.read_header(n), n))
                    for n in headers.HEADER_NAMES)
    assert mod_total == 584
