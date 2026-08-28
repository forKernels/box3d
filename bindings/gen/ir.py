"""The intermediate representation shared by every backend.

Backends read this and nothing else. Adding a target language means adding a
backend, not touching the parser -- which is what makes the planned JavaScript
work cheap rather than a second parser.
"""
from dataclasses import dataclass, field


@dataclass(frozen=True)
class Param:
    type: str
    name: str


@dataclass(frozen=True)
class Function:
    name: str
    ret: str
    params: list
    header: str
    line: int
    doc: str = ""


@dataclass(frozen=True)
class Field:
    type: str
    name: str
    count: int = 1          # >1 for array members
    doc: str = ""
    #: True for an anonymous union/struct member. ctypes models these with
    #: _anonymous_, which keeps the inner names reachable on the outer type --
    #: exactly as C does, so offsetof() comparisons still line up.
    anonymous: bool = False
    #: Bit width for a bitfield member, 0 for an ordinary field. C forbids
    #: offsetof() on a bitfield, so the ABI probe checks the containing
    #: struct's size but cannot check these members' offsets.
    bits: int = 0


@dataclass(frozen=True)
class Struct:
    name: str
    fields: list
    header: str
    line: int
    doc: str = ""
    align: int = 0          # from B3_ALIGN_AS(N); 0 means natural alignment
    is_union: bool = False
    #: True for a synthetic type generated for an anonymous nested aggregate.
    synthetic: bool = False


@dataclass(frozen=True)
class EnumValue:
    name: str
    value: int
    doc: str = ""


@dataclass(frozen=True)
class Enum:
    name: str
    values: list
    header: str
    line: int
    doc: str = ""


@dataclass(frozen=True)
class Callback:
    name: str
    ret: str
    params: list
    header: str
    line: int
    doc: str = ""


@dataclass
class Module:
    functions: list = field(default_factory=list)
    structs: list = field(default_factory=list)
    enums: list = field(default_factory=list)
    callbacks: list = field(default_factory=list)
    #: Functions that expand to `static inline` and so emit no linkable symbol.
    #: Covers B3_INLINE, B3_FORCE_INLINE and B3_ID_INLINE at once, because the
    #: preprocessor has already reduced all three to the same thing.
    inline_names: list = field(default_factory=list)
    #: Plain typedef aliases, e.g. {"b3Pos": "b3Vec3"} in a single-precision
    #: build. Resolving these is not optional: b3Pos is an ALIAS by default and
    #: a distinct struct only under BOX3D_DOUBLE_PRECISION.
    aliases: dict = field(default_factory=dict)
    #: Opaque forward-declared types, e.g. `typedef struct b3Recording
    #: b3Recording;`. Reachable only behind a pointer.
    opaque: list = field(default_factory=list)
    #: True when preprocessed with BOX3D_DOUBLE_PRECISION. Changes the ABI.
    double_precision: bool = False
