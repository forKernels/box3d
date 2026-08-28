"""Preprocessed C -> IR.

Emits nothing and knows no target language.

Input is the output of `preprocess.preprocess()`, not the raw headers. That
choice is load-bearing: conditional compilation, macro array extents and the
three inline macros are all resolved by the compiler before this module sees
them, so there is nothing here that reimplements the preprocessor badly.

Anything this cannot parse is a hard error naming what it choked on -- never a
silent skip, because a skipped symbol is invisible until something downstream
dangles.
"""
import re

from . import ir
from .preprocess import API_MARKER
from .scan import strip_comments


class ParseError(Exception):
    pass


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


def _match_brace(text: str, open_idx: int, where: str) -> int:
    """Index just past the '}' matching the '{' at `open_idx`."""
    depth = 0
    for i in range(open_idx, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return i + 1
    raise ParseError(f"{where}: unbalanced braces")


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
            ptype = _normalise_type(ptype + " *")   # arrays decay to pointers
        out.append(ir.Param(ptype, m.group("name")))
    return out


# --- fields ---------------------------------------------------------------

_NESTED_OPEN = re.compile(r"\b(?P<kind>union|struct)\s+(?P<tag>\w+)?\s*\{")


#: `RET ( *name )( params )` -- a function-pointer member, e.g. every field of
#: b3DebugDraw. Hoisted into a synthetic callback type, like anonymous unions.
_FUNC_PTR_FIELD = re.compile(
    r"^(?P<ret>.+?)\(\s*\*+\s*(?P<name>\w+)\s*\)\s*\((?P<params>.*)\)$")


def _parse_plain_fields(chunk: str, where: str, owner: str = "", cb_sink=None) -> list:
    fields = []
    for stmt in chunk.split(";"):
        stmt = " ".join(stmt.split())
        if not stmt:
            continue

        fp = _FUNC_PTR_FIELD.match(stmt)
        if fp:
            if cb_sink is None:
                raise ParseError(f"{where}: function-pointer field {stmt!r} "
                                 f"has nowhere to hoist its type")
            synth = f"{owner}_{fp.group('name')}_fn"
            cb_sink.append(ir.Callback(
                synth, _normalise_type(fp.group("ret")),
                _parse_params(fp.group("params"), where), "", 0))
            fields.append(ir.Field(synth, fp.group("name")))
            continue

        # Bitfield: `uint32_t axis : 2`. C forbids offsetof on these, so the
        # ABI probe checks the containing struct's size but not their offsets.
        bm = re.match(r"^(?P<decl>.+?)\s*:\s*(?P<bits>\d+)$", stmt)
        bits = 0
        if bm:
            stmt, bits = bm.group("decl").strip(), int(bm.group("bits"))

        declarators = _split_top_level(stmt)
        if len(declarators) > 1:
            # "double x, y, z" -- the type belongs to the first declarator only.
            m = re.match(r"^(?P<type>.*?[\s*])(?P<name>[A-Za-z_]\w*)$", declarators[0])
            if not m:
                raise ParseError(f"{where}: cannot parse field {declarators[0]!r}")
            ftype = _normalise_type(m.group("type"))
            names = [m.group("name")] + [d.strip().lstrip("*") for d in declarators[1:]]
            fields.extend(ir.Field(ftype, n, bits=bits) for n in names)
            continue

        m = re.match(
            r"^(?P<type>.*?[\s*])(?P<name>[A-Za-z_]\w*)\s*(\[\s*(?P<count>\d+)\s*\])?$",
            stmt)
        if not m:
            raise ParseError(f"{where}: cannot parse field {stmt!r}")
        # After preprocessing every array extent is a literal. A non-literal
        # here means the input was NOT preprocessed, which would silently
        # produce a 1-element array where C has 128.
        if "[" in stmt and not m.group("count"):
            raise ParseError(
                f"{where}: array extent in {stmt!r} is not a literal. Parse "
                f"preprocessed output, not raw headers.")
        count = int(m.group("count")) if m.group("count") else 1
        fields.append(ir.Field(_normalise_type(m.group("type")), m.group("name"),
                               count, bits=bits))
    return fields


def _parse_fields(body: str, where: str, owner: str, sink: list, cb_sink=None) -> list:
    """Parse a struct/union body, hoisting nested aggregates into `sink`.

    Box3D nests unions inside four structs, some anonymous and some named
    (b3MeshNode's is named `data`). C makes ANONYMOUS members
    reachable on the outer type and ctypes' _anonymous_ does the same, so
    offsetof() parity still holds for the inner names.
    """
    fields, pos, anon_n = [], 0, 0
    while pos < len(body):
        m = _NESTED_OPEN.search(body, pos)
        if not m:
            fields.extend(_parse_plain_fields(body[pos:], where, owner, cb_sink))
            break

        fields.extend(_parse_plain_fields(body[pos:m.start()], where, owner, cb_sink))

        open_idx = body.index("{", m.start())
        close = _match_brace(body, open_idx, where)
        inner_body = body[open_idx + 1:close - 1]
        semi = body.index(";", close - 1)
        declarator = body[close:semi].strip()

        synth = f"{owner}_{m.group('kind')}{anon_n}"
        anon_n += 1
        sink.append(ir.Struct(
            name=synth,
            fields=_parse_fields(inner_body, where, synth, sink, cb_sink),
            header="", line=0,
            is_union=(m.group("kind") == "union"),
            synthetic=True))

        if declarator:
            fields.append(ir.Field(synth, declarator))
        else:
            fields.append(ir.Field(synth, f"_anon{anon_n - 1}", anonymous=True))
        pos = semi + 1
    return fields


# --- top level ------------------------------------------------------------

_AGGREGATE_OPEN = re.compile(r"\btypedef\s+(?P<kind>struct|enum|union)\s+(?P<tag>\w+)?\s*\{")
_API_DECL = re.compile(re.escape(API_MARKER))
_INLINE_DECL = re.compile(
    r"\bstatic\s+(?:__forceinline|inline(?:\s+__attribute__\s*\(\([^)]*\)\))?)\s+"
    r"[^;{]*?\b(?P<name>\w+)\s*\(")


def _line_of(text: str, pos: int) -> int:
    return text.count("\n", 0, pos) + 1


def _eval_enumerator(expr: str, seen: dict, where: str) -> int:
    """Evaluate an enumerator initialiser.

    Box3D writes enumerators as expressions over earlier ones, e.g.
    `b3_allConcaveEdges = b3_concaveEdge1 | b3_concaveEdge2 | b3_concaveEdge3`.
    Only integer literals, names already defined in this enum, and
    bitwise/arithmetic operators are permitted; anything else raises rather
    than guessing.
    """
    import ast

    ops = {
        ast.BitOr: lambda a, b: a | b, ast.BitAnd: lambda a, b: a & b,
        ast.BitXor: lambda a, b: a ^ b, ast.LShift: lambda a, b: a << b,
        ast.RShift: lambda a, b: a >> b, ast.Add: lambda a, b: a + b,
        ast.Sub: lambda a, b: a - b, ast.Mult: lambda a, b: a * b,
    }

    def ev(node):
        if isinstance(node, ast.Expression):
            return ev(node.body)
        if isinstance(node, ast.Constant) and isinstance(node.value, int):
            return node.value
        if isinstance(node, ast.Name):
            if node.id not in seen:
                raise ParseError(f"{where}: enumerator refers to unknown name {node.id!r}")
            return seen[node.id]
        if isinstance(node, ast.BinOp) and type(node.op) in ops:
            return ops[type(node.op)](ev(node.left), ev(node.right))
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.USub, ast.Invert)):
            v = ev(node.operand)
            return -v if isinstance(node.op, ast.USub) else ~v
        raise ParseError(f"{where}: unsupported enumerator expression {expr!r}")

    cleaned = expr.strip().rstrip("uUlL").strip()
    try:
        tree = ast.parse(cleaned, mode="eval")
    except SyntaxError:
        raise ParseError(f"{where}: cannot parse enumerator expression {expr!r}")
    return ev(tree)


def parse_preprocessed(text: str, source: str = "<preprocessed>") -> ir.Module:
    """Parse preprocessed Box3D headers into the IR."""
    mod = ir.Module()
    consumed = []          # (start, end) spans of aggregates, so the linear
                           # typedef/function scans can skip over them

    # --- aggregates: typedef struct/enum/union { ... } Name; --------------
    pos = 0
    while True:
        m = _AGGREGATE_OPEN.search(text, pos)
        if not m:
            break
        line = _line_of(text, m.start())
        where = f"{source}:{line}"
        open_idx = text.index("{", m.start())
        close = _match_brace(text, open_idx, where)
        semi = text.find(";", close - 1)
        if semi == -1:
            raise ParseError(f"{where}: typedef has no terminating ';'")
        name = text[close:semi].strip()
        if not re.fullmatch(r"\w+", name):
            raise ParseError(f"{where}: unexpected typedef declarator {name!r}")
        body = text[open_idx + 1:close - 1]

        if m.group("kind") == "enum":
            values, seen, nxt = [], {}, 0
            for raw in _split_top_level(body):
                item = raw.strip().rstrip(",").strip()
                if not item:
                    continue
                if "=" in item:
                    ename, _, val = item.partition("=")
                    ename = ename.strip()
                    nxt = _eval_enumerator(val, seen, where)
                else:
                    ename = item
                values.append(ir.EnumValue(ename, nxt))
                seen[ename] = nxt
                nxt += 1
            mod.enums.append(ir.Enum(name, values, source, line))
        else:
            nested = []
            fields = _parse_fields(body, where, name, nested, mod.callbacks)
            mod.structs.extend(
                ir.Struct(n.name, n.fields, source, line,
                          is_union=n.is_union, synthetic=True) for n in nested)
            mod.structs.append(ir.Struct(
                name, fields, source, line,
                is_union=(m.group("kind") == "union")))

        consumed.append((m.start(), semi + 1))
        pos = semi + 1

    def _inside_aggregate(idx: int) -> bool:
        return any(a <= idx < b for a, b in consumed)

    # --- exported functions ----------------------------------------------
    for m in _API_DECL.finditer(text):
        line = _line_of(text, m.start())
        where = f"{source}:{line}"
        end = text.find(";", m.end())
        if end == -1:
            raise ParseError(f"{where}: exported declaration has no terminating ';'")
        body = text[m.end():end]
        if "(" not in body:
            raise ParseError(f"{where}: not a function declaration: {body.strip()!r}")
        sig, _, rest = body.partition("(")
        params_text = rest.rsplit(")", 1)[0]
        tokens = sig.split()
        if len(tokens) < 2:
            raise ParseError(f"{where}: cannot split return type and name from {sig.strip()!r}")
        stars = tokens[-1].count("*")
        fname = tokens[-1].replace("*", "")
        ret = _normalise_type(" ".join(tokens[:-1]) + ("*" * stars))
        mod.functions.append(ir.Function(fname, ret, _parse_params(params_text, where),
                                         source, line))

    # --- callbacks, aliases, opaque types ---------------------------------
    for m in re.finditer(r"\btypedef\b", text):
        if _inside_aggregate(m.start()):
            continue
        line = _line_of(text, m.start())
        where = f"{source}:{line}"
        semi = text.find(";", m.end())
        if semi == -1:
            continue
        decl = " ".join(text[m.end():semi].split())
        if not decl:
            continue

        if "(" in decl:
            # typedef RET name( params );  -- a function type
            sig, _, rest = decl.partition("(")
            tokens = sig.split()
            if len(tokens) < 2:
                raise ParseError(f"{where}: cannot parse callback typedef {decl!r}")
            cname = tokens[-1].replace("*", "")
            cret = _normalise_type(" ".join(tokens[:-1]) + ("*" * tokens[-1].count("*")))
            mod.callbacks.append(ir.Callback(
                cname, cret, _parse_params(rest.rsplit(")", 1)[0], where), source, line))
            continue

        tokens = decl.split()
        if len(tokens) < 2:
            raise ParseError(f"{where}: cannot parse typedef {decl!r}")
        alias = tokens[-1]
        target = _normalise_type(" ".join(tokens[:-1]))
        if target.startswith("struct ") and target[7:] == alias:
            mod.opaque.append(alias)       # typedef struct X X;  (opaque)
        else:
            mod.aliases[alias] = target

    # --- unbindable inline functions --------------------------------------
    seen_inline = set()
    for m in _INLINE_DECL.finditer(text):
        if _inside_aggregate(m.start()):
            continue
        seen_inline.add(m.group("name"))
    mod.inline_names = sorted(seen_inline)

    return mod


def collect_docs() -> dict:
    """Doc comments, keyed by declared name, read from the RAW headers.

    Preprocessing discards comments, so documentation comes from the source
    while structure comes from the compiler. Each is authoritative about a
    different thing.
    """
    from . import headers

    docs, buf = {}, []
    decl = re.compile(r"\b(?P<name>b3\w+)\s*\(")
    for hname in headers.HEADER_NAMES:
        for raw in headers.read_header(hname).splitlines():
            stripped = raw.strip()
            if stripped.startswith("///"):
                buf.append(stripped[3:].strip())
                continue
            if stripped and buf:
                m = decl.search(stripped)
                if m:
                    docs.setdefault(m.group("name"), "\n".join(buf).strip())
                else:
                    m2 = re.search(r"\}\s*(?P<name>b3\w+)\s*;", stripped)
                    if m2:
                        docs.setdefault(m2.group("name"), "\n".join(buf).strip())
            if not stripped.startswith("///"):
                buf = []
    return docs


def parse_module(double_precision: bool = False) -> ir.Module:
    from . import preprocess

    text = preprocess.preprocess(double_precision=double_precision)
    mod = parse_preprocessed(text)
    mod.double_precision = double_precision

    docs = collect_docs()
    mod.functions = [
        ir.Function(f.name, f.ret, f.params, f.header, f.line, docs.get(f.name, ""))
        for f in mod.functions]
    mod.structs = [
        ir.Struct(s.name, s.fields, s.header, s.line, docs.get(s.name, ""),
                  s.align, s.is_union, s.synthetic)
        for s in mod.structs]

    # The fail-loud invariant, now checkable against the compiler itself.
    expected = preprocess.marker_count(text)
    if len(mod.functions) != expected:
        raise ParseError(
            f"parsed {len(mod.functions)} exported functions but the "
            f"preprocessor emitted {expected} {API_MARKER} markers. A "
            f"declaration was skipped silently, which is exactly what this "
            f"check exists to prevent.")
    return mod
