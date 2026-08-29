from gen import headers, scan


def test_header_list_matches_disk():
    on_disk = {p.name for p in headers.INCLUDE_DIR.glob("*.h")}
    assert set(headers.HEADER_NAMES) == on_disk


def test_counts_api_tokens_on_one_line():
    assert scan.count_api_tokens("B3_API void b3Foo( void );") == 1


def test_counts_api_tokens_across_lines():
    text = "B3_API void b3Foo( int a,\n                   int b );"
    assert scan.count_api_tokens(text) == 1


def test_ignores_the_macro_definition_itself():
    text = '#define B3_API extern "C" BOX3D_EXPORT\nB3_API void b3Foo( void );'
    assert scan.count_api_tokens(text) == 1


def test_ignores_b3_api_inside_a_comment():
    text = "/// see B3_API usage\nB3_API void b3Foo( void );"
    assert scan.count_api_tokens(text) == 1


def test_ignores_b3_api_inside_a_block_comment():
    text = "/* B3_API void b3Hidden( void ); */\nB3_API void b3Foo( void );"
    assert scan.count_api_tokens(text) == 1


def test_real_headers_have_the_expected_total():
    """587 declarations: 584 upstream, plus this fork's three batch writes.

    Note `grep -c B3_API include/box3d/*.h` over-reports by two, because two of
    the matching lines are the `#define B3_API` macro definitions in base.h
    (:39 for C++, :53 for C). The scanner excludes them by anchoring on B3_API
    at line start, where a #define has `#define ` in front of it. That
    discrepancy is why this count is measured rather than grepped.
    """
    total = sum(scan.count_api_tokens(headers.read_header(n)) for n in headers.HEADER_NAMES)
    assert total == 587


def test_macro_definitions_are_excluded_from_the_real_headers():
    """Guards the specific over-count above: base.h must contribute 13, not 15."""
    assert scan.count_api_tokens(headers.read_header("base.h")) == 13
