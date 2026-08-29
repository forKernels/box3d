"""Counts B3_API declarations without parsing them.

This exists solely to cross-check the parser. It must NOT share code with
parse.py: a cross-check that shares an implementation with the thing it checks
is not a cross-check.

The check it enables is the fail-loud invariant -- if the parser finds fewer
declarations than this counts, a symbol has gone missing silently, which is the
failure mode that costs months before anyone notices.
"""
import re

# A declaration begins with B3_API at the start of a line (optionally indented).
# The `#define B3_API ...` in base.h is NOT matched, because there B3_API is
# preceded by `#define ` and so is not at line start.
_DECL = re.compile(r"^[ \t]*B3_API\b", re.M)


def strip_comments(text: str) -> str:
    """Remove block and line comments while preserving line numbering.

    String and character literals are skipped over so a '//' inside one is not
    mistaken for the start of a comment.
    """
    out = []
    i, n = 0, len(text)
    while i < n:
        ch = text[i]
        if text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j == -1 else j + 2
            out.append("\n" * text.count("\n", i, j))
            i = j
        elif text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j == -1 else j
        elif ch in "\"'":
            quote = ch
            out.append(ch)
            i += 1
            while i < n:
                if text[i] == "\\":
                    out.append(text[i:i + 2])
                    i += 2
                    continue
                out.append(text[i])
                if text[i] == quote:
                    i += 1
                    break
                i += 1
        else:
            out.append(ch)
            i += 1
    return "".join(out)


# Kept as a private alias: parse.py imports it, and the leading underscore in
# the original draft made that read like a layering violation when it is not.
_strip_comments = strip_comments


def api_token_lines(text: str) -> list[int]:
    """1-indexed line numbers on which an exported declaration begins."""
    clean = strip_comments(text)
    return [clean.count("\n", 0, m.start()) + 1 for m in _DECL.finditer(clean)]


def count_api_tokens(text: str) -> int:
    return len(api_token_lines(text))
