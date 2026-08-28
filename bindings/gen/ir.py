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


@dataclass(frozen=True)
class Struct:
    name: str
    fields: list
    header: str
    line: int
    doc: str = ""
    align: int = 0          # from B3_ALIGN_AS(N); 0 means natural alignment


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
    inline_names: list = field(default_factory=list)
