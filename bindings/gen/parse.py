"""Headers -> IR.

Emits nothing and knows no target language. Anything it cannot parse is a hard
error naming file:line -- never a silent skip, because a skipped symbol is
invisible until something downstream dangles.
"""
import re

from . import ir
from .scan import strip_comments


class ParseError(Exception):
    pass


_API = re.compile(r"^[ \t]*B3_API\b", re.M)
_INLINE = re.compile(r"^[ \t]*B3_INLINE\b[^;{]*?\b(?P<name>\w+)\s*\(", re.M)


def _normalise_type(text: str) -> str:
    """Collapse whitespace and put a single space before each '*'."""
    t = " ".join(text.split())
    t = t.replace("*", " * ")
    return " ".join(t.split())


def _split_top_level(text: str, sep: str = ",") -> list:
    """Split on `sep`, ignoring separators nested in parens or brackets."""
    parts, depth, cur = [], 0, []
    for ch in text:
        if ch in "([":
            depth += 1
        elif ch in ")]":
            depth -= 1
        if ch == sep and depth == 0:
            parts.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
    if "".join(cur).strip():
        parts.append("".join(cur))
    return [p.strip() for p in parts if p.strip()]


def _parse_params(text: str, where: str) -> list:
    inner = " ".join(text.split())
    if inner in ("", "void"):
        return []
    out = []
    for raw in _split_top_level(inner):
        piece = raw.strip()
        m = re.match(r"^(?P<type>.*?[\s*])(?P<name>[A-Za-z_]\w*)\s*(?P<arr>\[\s*\w*\s*\])?$",
                     piece)
        if not m:
            raise ParseError(f"{where}: cannot parse parameter {piece!r}")
        ptype = _normalise_type(m.group("type"))
        if m.group("arr"):
            # An array parameter decays to a pointer in C.
            ptype = _normalise_type(ptype + " *")
        out.append(ir.Param(ptype, m.group("name")))
    return out


def _line_of(text: str, pos: int) -> int:
    return text.count("\n", 0, pos) + 1


def _collect_doc_comments(text: str) -> dict:
    """Map a declaration's 1-indexed line to the /// block immediately above it."""
    docs, buf = {}, []
    for idx, raw in enumerate(text.splitlines(), start=1):
        stripped = raw.strip()
        if stripped.startswith("///"):
            buf.append(stripped[3:].strip())
        elif stripped:
            if buf:
                docs[idx] = "\n".join(buf).strip()
            buf = []
        else:
            buf = []
    return docs


def parse_functions(text: str, header_name: str) -> list:
    clean = strip_comments(text)
    docs = _collect_doc_comments(text)
    out = []
    for m in _API.finditer(clean):
        line = _line_of(clean, m.start())
        where = f"{header_name}:{line}"
        end = clean.find(";", m.end())
        if end == -1:
            raise ParseError(f"{where}: declaration has no terminating ';'")
        body = clean[m.end():end]
        if "(" not in body or ")" not in body:
            raise ParseError(f"{where}: not a function declaration: {body.strip()!r}")
        sig, _, rest = body.partition("(")
        params_text = rest.rsplit(")", 1)[0]
        tokens = sig.split()
        if len(tokens) < 2:
            raise ParseError(f"{where}: cannot split return type and name from {sig.strip()!r}")
        stars = tokens[-1].count("*")
        name = tokens[-1].replace("*", "")
        ret = _normalise_type(" ".join(tokens[:-1]) + ("*" * stars))
        out.append(ir.Function(
            name=name,
            ret=ret,
            params=_parse_params(params_text, where),
            header=header_name,
            line=line,
            doc=docs.get(line, ""),
        ))
    return out


def parse_inline_names(text: str) -> list:
    """Header-only functions. Not linkable, therefore not bindable."""
    return [m.group("name") for m in _INLINE.finditer(strip_comments(text))]


def parse_module():
    from . import headers

    mod = ir.Module()
    for name in headers.HEADER_NAMES:
        text = headers.read_header(name)
        mod.functions.extend(parse_functions(text, name))
        mod.inline_names.extend(parse_inline_names(text))
    return mod
