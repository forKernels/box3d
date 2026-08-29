# Notice

## Box3D

This repository is a fork of [Box3D](https://github.com/erincatto/box3d) by
Erin Catto, used under the MIT Licence.

**Copyright (c) 2026 Erin Catto.** The physics engine is his work.

The upstream copyright and permission notice is retained verbatim in
[`LICENSE`](LICENSE), and ships alongside every binary this repository
produces — see `bindings/python/box3d/_bin/BOX3D-LICENSE.txt`, which a test
(`tests/test_box3d_licence.py`) asserts is present and byte-identical to
`LICENSE`.

## Additions in this fork

Copyright (c) 2026 The Fantastic Planet, likewise under the MIT Licence.

**Coupling API** — batch access to body state and shape geometry for external
solvers that need to read Box3D bodies and push impulses back. Each entry point
takes id arrays, so a caller with N bodies makes one call rather than N:

Read: `b3Body_GetSnapshots`, `b3Shape_GetGeometries`,
`b3Shape_GetClosestPoints`.

Write: `b3Body_SetTargetTransforms` (kinematic pose drive),
`b3Body_SetTransforms` (teleport), `b3Body_SetVelocities`,
`b3Body_ApplyImpulses`.

**Language bindings** — [`bindings/`](bindings/README.md): a generator that
reads the preprocessed public headers and emits complete Python bindings, plus
an ABI probe that verifies them against compiler-measured struct layouts.
JavaScript is planned on the same generator.

**Two upstream fixes**

- `b3World_DumpShapeBounds` was declared `B3_API` at `box3d.h:240` with no
  definition anywhere in `src/`, so no build of Box3D exported it and any
  caller got an unresolved symbol. It is implemented here, writing
  `box3d_bounds.txt` as its own documentation describes.
- `b3HeightFieldDef` had no default constructor while documenting that its
  `scale` must be positive, and nothing enforced it — a zeroed scale collapses
  the field onto the origin silently. Added `b3DefaultHeightFieldDef()` and an
  assertion in `b3CreateHeightField`.

## What was not changed

No upstream simulation behaviour has been modified. `src/` differs from
upstream only by the coupling API implementations and the one fix listed
above.
