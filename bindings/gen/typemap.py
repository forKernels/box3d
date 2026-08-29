"""C type spellings -> ctypes spellings.

Aliases are resolved here rather than in the emitter, because the alias set is
build-dependent: `b3Pos` is `b3Vec3` in a single-precision build and a struct
of its own under BOX3D_DOUBLE_PRECISION. Emitting the alias name blindly would
produce a binding that is right for one build and silently wrong for the other.
"""

SCALARS = {
    "void": "None",
    "bool": "ctypes.c_bool",
    "_Bool": "ctypes.c_bool",
    "char": "ctypes.c_char",
    "signed char": "ctypes.c_byte",
    "unsigned char": "ctypes.c_ubyte",
    "short": "ctypes.c_short",
    "short int": "ctypes.c_short",
    "unsigned short": "ctypes.c_ushort",
    "unsigned short int": "ctypes.c_ushort",
    "int": "ctypes.c_int",
    "signed int": "ctypes.c_int",
    "unsigned int": "ctypes.c_uint",
    "unsigned": "ctypes.c_uint",
    "long": "ctypes.c_long",
    "long int": "ctypes.c_long",
    "unsigned long": "ctypes.c_ulong",
    "long long": "ctypes.c_longlong",
    "unsigned long long": "ctypes.c_ulonglong",
    "float": "ctypes.c_float",
    "double": "ctypes.c_double",
    "long double": "ctypes.c_longdouble",
    "size_t": "ctypes.c_size_t",
    "ptrdiff_t": "ctypes.c_ssize_t",
    "int8_t": "ctypes.c_int8",
    "uint8_t": "ctypes.c_uint8",
    "int16_t": "ctypes.c_int16",
    "uint16_t": "ctypes.c_uint16",
    "int32_t": "ctypes.c_int32",
    "uint32_t": "ctypes.c_uint32",
    "int64_t": "ctypes.c_int64",
    "uint64_t": "ctypes.c_uint64",
}


class UnknownType(KeyError):
    pass


def resolve_alias(name: str, aliases: dict, _depth: int = 0) -> str:
    """Follow a typedef alias chain to its underlying spelling."""
    if _depth > 16:
        raise UnknownType(f"alias cycle resolving {name!r}")
    target = aliases.get(name)
    if target is None:
        return name
    return resolve_alias(target, aliases, _depth + 1)


def to_ctypes(c_type: str, known: set, aliases: dict = None) -> str:
    """Map one C type spelling to its ctypes spelling.

    `known` is every generated type name (structs, unions, enums, callbacks,
    opaque). Raises rather than guessing on anything unrecognised -- a guessed
    type is a wrong ABI, and a wrong ABI does not raise at runtime.
    """
    aliases = aliases or {}
    t = " ".join(c_type.replace("const", " ").replace("volatile", " ").split())
    stars = t.count("*")
    base = " ".join(t.replace("*", " ").split())

    if base.startswith("struct "):
        base = base[7:]
    elif base.startswith("enum "):
        base = base[5:]
    elif base.startswith("union "):
        base = base[6:]

    resolved = base if base in SCALARS or base in known else resolve_alias(base, aliases)

    if stars:
        if resolved == "char":
            return "ctypes.c_char_p" if stars == 1 else "ctypes.POINTER(ctypes.c_char_p)"
        if resolved == "void":
            return "ctypes.c_void_p" if stars == 1 else "ctypes.POINTER(ctypes.c_void_p)"
        inner = SCALARS.get(resolved) or (resolved if resolved in known else None)
        if inner is None:
            raise UnknownType(f"unknown type {c_type!r} (resolved to {resolved!r})")
        for _ in range(stars):
            inner = f"ctypes.POINTER({inner})"
        return inner

    if resolved in SCALARS:
        return SCALARS[resolved]
    if resolved in known:
        return resolved
    raise UnknownType(f"unknown type {c_type!r} (resolved to {resolved!r})")
