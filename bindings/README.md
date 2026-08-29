# Box3D language bindings

Complete Python bindings for Box3D, generated from the C headers so they cannot
drift from the engine. JavaScript is planned on the same generator.

The physics engine is Box3D by Erin Catto (MIT). See [`../NOTICE.md`](../NOTICE.md).

## Use

```python
from box3d import api

with api.World(gravity=(0, 0, -9.81)) as w:
    w.add_ground()                                   # top surface at z = 0
    ball = w.add_dynamic_sphere(radius=0.5, position=(0, 0, 5))

    for _ in range(240):
        w.step(1 / 60, substeps=4)

    print(w.body_position(ball))                     # ~[0, 0, 0.5]
```

Every exported function is reachable, wrapped or not:

```python
import box3d

box3d.version                    # (0, 2, 0), read from the library
box3d.lib.b3GetByteCount()
help(box3d.lib.b3CreateWorld)    # upstream's own Doxygen text
```

### The batch path

Reading N bodies one at a time is the wrong shape for a per-frame loop. The
coupling API reads them all in one call, into a buffer that is reused:

```python
import numpy as np
from box3d import api

snaps = w.snapshots(body_ids)          # one call, zero copy
xyz   = api.positions_of(snaps)        # (N, 3) float32 view
quat  = api.quaternions_of(snaps)      # (N, 4) float32 view, xyzw
awake = snaps["isAwake"]

w.apply_impulses(body_ids, linear, angular)
```

`snapshots()` returns a **view into a buffer the World reuses**, so copy it if
it must survive the next call. An unresolvable id comes back with `isValid`
false rather than raising, so a whole scene's ids can be passed without
pre-filtering.

### Writing back

The read path has a matching write path, because a host that only reads is half
a pipeline. Animating N colliders one `b3Body_SetTransform` at a time costs N
ctypes calls per frame and throws away the batching exactly where a real scene
needs it:

```python
w.push_transforms(body_ids, positions, quats_xyzw, dt)   # kinematic: drive velocity
w.teleport(body_ids, positions, rotations)               # seed or scrub
w.set_velocities(body_ids, linear, angular)              # velocity write-back
w.apply_impulses(body_ids, linear, angular)              # force domain
```

**`push_transforms` is the one to reach for when animating.** It drives velocity
toward the target pose, so contacts behave as though the body really moved.

`teleport` leaves velocity at zero, and the consequence is total rather than
partial. Measured: a box teleported along a path straight through a dynamic
sphere interpenetrated it by 0.9 m across 35 consecutive frames and the sphere
**never moved** — final position 0.0000, final velocity 0.0000. The identical
sweep driven with `push_transforms` carried the sphere to x = 2.67 at
vx = 3.36. A teleported collider is not a weak collider; it is not a collider.

So `teleport` is right for seeding a scene or scrubbing a timeline, and wrong
for anything that moves while the solver is running.

Static bodies and invalid ids are skipped, and each call returns how many bodies
it actually touched.

### Quaternion order

Box3D stores `b3Quat` as `{b3Vec3 v; float s;}` — that is **xyzw**, the same as
Warp and the **opposite** of Blender's wxyz. The bindings do not swizzle: the
conversion belongs at the host boundary where it is visible and testable, not
hidden inside an accessor.

### Time

`step(dt, substeps)` takes the timestep from its caller. The bindings keep no
clock and build no accumulator, so Box3D can take part in a co-simulation
alongside other solvers rather than driving one. `n` steps of `dt` is exactly
`n` steps of `dt` however the caller splits them, and a test asserts it.

## Install

```bash
pip install box3d
```

The shared library is bundled in the wheel. Nothing to build, nothing to locate.

Both Windows ABIs ship (`_bin/msvc`, `_bin/gnu`) because an MSVC-only build
breaks gfortran-linked consumers on `_fltused` and a GNU-only build breaks MSVC
consumers on `___chkstk_ms`. MSVC is the default; set `BOX3D_ABI=gnu` to pick
the other, or `BOX3D_LIBRARY=/path/to/box3d.dll` to use your own build.

### Blender

`ctypes` + `numpy` only — both bundled with Blender, and neither `cffi` nor
`pybind11` is. Because nothing is compiled against the Python ABI, **one wheel
covers every Blender**: 3.6 (Python 3.10), 4.5 and 5.0 (3.11), 5.2 (3.13). A
compiled extension would need a separate build per Python version.

## Building the library

```bash
bash bindings/build_shared.sh        # both Windows ABIs, self-contained
```

Self-contained matters: without `-static-libgcc` the MinGW build imports
`libgcc_s_seh-1.dll` and will not load on a machine with no MSYS2 — which is
every machine a wheel reaches.

## Regenerating

```bash
cd bindings
python -m gen --backend python-ctypes --out python/box3d/_ffi.py
python -m gen --backend pyi          --out python/box3d/_ffi.pyi
python -m gen --backend abi-probe    --out abi/abi_probe.c
```

Add `--double-precision` for a `BOX3D_DOUBLE_PRECISION` build. That flag
changes the ABI — `b3Pos` becomes three doubles instead of an alias of
`b3Vec3` — so the bindings and the library must agree. They are checked against
each other at load time rather than trusted.

### How the generator works

It runs the **C preprocessor** over the public headers and parses that, rather
than reading the raw text. The headers use conditional compilation, macro array
extents, macro-guarded declarations and three different inline macros; a parser
reading raw text has to reimplement the preprocessor to get any of it right,
and gets it wrong quietly. `BOX3D_EXPORT` is defined to a marker so exported
declarations stay identifiable afterwards — an extension point `config.h`
documents.

If it cannot parse a declaration it **fails**, naming what it choked on. It
never skips one silently, because a skipped symbol is invisible until something
downstream dangles.

Documentation is read from the raw headers, since preprocessing discards
comments. The compiler is authoritative about what exists; the source about
what it means.

## Testing

```bash
cd bindings/python && python -m pytest -v
```

`test_box3d_abi.py` is the gate. It compares every generated struct against
layouts measured by the compiler — size, alignment, and every field offset
across all 111 probed structs. A wrong ctypes layout corrupts memory rather
than raising, so nothing else is trustworthy until it passes.

The physics is asserted too, not merely the call sequence: a sphere of radius
0.5 dropped onto ground whose top is 0.0 must rest at 0.5, and a stack of four
boxes must neither sink nor collapse.

## What cannot be bound

- **`static inline` functions** (121 of them; `B3_INLINE`, `B3_FORCE_INLINE`
  and `B3_ID_INLINE` all reduce to this). They emit no linkable symbol, so
  `ctypes` cannot reach them at any level of effort. Listed in
  `box3d._ffi.EXCLUDED_INLINE`.
- **`b3InternalAssert`** — compiled only when `NDEBUG` is undefined
  (`base.h:131`). A Release library legitimately does not export it.
`b3InternalAssert` is in `box3d._ffi.EXPECTED_MISSING`, so its absence is never
mistaken for the wrong library being loaded.

## Upstream defects fixed in this fork

- `b3World_DumpShapeBounds` was declared at `box3d.h:240` without ever being
  defined, so no build of Box3D exported it and any caller got an unresolved
  symbol. **This fork implements it**, so it is bound and callable like
  anything else.
- `b3HeightFieldDef` had no `b3Default*Def()` while its own documentation says
  `scale` "must be positive" — and nothing checked. Zero-initialising it, the
  natural thing with no default available, collapses the field onto the origin
  with no other symptom. **Added `b3DefaultHeightFieldDef()`** returning
  `scale = (1, 1, 1)`, plus an assertion in `b3CreateHeightField`.

`tests/test_box3d_api_audit.py` keeps the sweep that found these running on
every change: nothing declared-but-unresolvable, nothing exported that is not
declared, every create-path def with a default constructor, and no
documentation referring to symbols or parameters that do not exist.

## Provenance

The loader checks that the library it opened is *this fork*, by looking for the
four coupling symbols. It does not check the version: `b3GetVersion` is
hardcoded in `src/core.c` and reports the same value for the fork and for stock
upstream, so a version check would accept an upstream build that then fails on
the first coupling call. Checking capability tests what the binary can actually
do.
