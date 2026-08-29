"""Python bindings for Box3D.

The physics engine is Box3D by Erin Catto, MIT licensed. These bindings and the
coupling API they expose are additions in the forKernels fork; see NOTICE.md.

Every one of Box3D's exported functions is reachable::

    import box3d
    v = box3d.lib.b3GetVersion()

and the ergonomic layer sits on top of that rather than in place of it::

    from box3d import api

    with api.World(gravity=(0, 0, -9.81)) as w:
        ball = w.add_dynamic_sphere(radius=0.5, position=(0, 0, 5))
        w.step(1 / 60)

The library is loaded lazily on first use of `box3d.lib`, so importing
`box3d._ffi` for inspection or code generation does not require a built
library to be present.
"""
from ._loader import PrecisionMismatch, ProvenanceError

__all__ = ["lib", "version", "PrecisionMismatch", "ProvenanceError"]

_lib = None
_missing = None


def _ensure():
    global _lib, _missing
    if _lib is None:
        from . import _loader
        _lib, _missing = _loader.open_library()
    return _lib


def __getattr__(name):
    """Lazy module attributes (PEP 562).

    `lib` triggers loading and validation on first access. Doing that at import
    time instead would make `import box3d._ffi` fail whenever the shared
    library is absent -- which is exactly the situation the generator and its
    tests run in.
    """
    if name == "lib":
        return _ensure()
    if name == "version":
        from . import _loader
        return _loader.version(_ensure())
    if name == "unresolved":
        _ensure()
        return tuple(_missing)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
