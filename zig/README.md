# Box3D in Zig: the strangler port

`src/<name>.c` is replaced, one file at a time, by `zig/<name>.zig` with the same
C ABI. The archive stays one `libbox3d.a`; C and Zig halves call each other
through the symbols, and share struct layouts through translate-c of
`zig/box3d_c.h` (`base.c`). When every `.c` is gone, the translated types give
way to native Zig ones.

## Landing a port

1. Write `zig/<name>.zig`. Add `"<name>"` to `ported` in `build.zig` and
   `.<name> = @import("<name>.zig")` to `ports` in `zig/root.zig`; it will not
   compile if the two lists differ.
2. Gate: `zig build test` passes with no subtest failing and the determinism
   hashes unchanged (`test_determinism.c`, the vehicle test's
   `hash 0x...`). Also run `zig build test -Dassert=true`; an assert that fires
   there is a finding to report, not something to silence.
3. One commit per C file: `port(zig): <name>.c`.

## Rules

- **Literal translation.** Statement for statement, the C's float operation
  order, its constants as written. No algebraic tidying, no `@mulAdd` unless the
  C calls `fmaf`: the C builds with `-ffp-contract=off` and the determinism
  hashes are bit exact. Zig's default float mode already never fuses.
- **Exports.** Every non-`static` function and global keeps its C name and
  signature: `pub export fn` / `export var`. `static` becomes plain `fn`/`var`.
  Exported pointer params: `*T`/`*const T` where the C never passes NULL,
  `?*T` where it may, `[*]T` for arrays; keep `[*c]T` only for a nullable array.
- **Calls.** Call anything through `base.c` (`c.b3Foo`), ported or not: an
  extern declaration and a Zig export of the same symbol link to one function.
  Header `static inline` functions come through translate-c; port one locally
  only where translation gave `@compileError`.
- **Integers.** Make C's implicit conversions explicit (`@intCast`,
  `@floatFromInt`). Use wrapping ops (`+%`, `*%`, `<<` on unsigned) only where
  the C relies on wrap (hashes, RNG); elsewhere plain ops, so an overflow that
  would corrupt memory in C panics in ReleaseSafe.
- **Shared helpers.** `zig/array.zig` is container.h's `b3Array_*` macros, same
  growth policies: `array.push(&world.bodies, b)` for `b3Array_Push(world->bodies, b)`.
  `verstable.h` instantiations (name_cache, hull, compound, mesh, recording,
  replay) go in one generic `zig/verstable.zig`, the same probing and iteration
  order: whoever ports name_cache.c writes it first.
- **Asserts.** `B3_ASSERT(x)` is `base.assert(x)`. `B3_CHECK_INPUT` logs with
  `c.b3Log` and returns, as the macro does.
- **SIMD** (`simd.c`, `wide4.c`, `wide8.c`, the `*_wide.inl`): `@Vector` with
  the same lane operations. Upstream avoids approximate rsqrt/rcp for
  determinism, so exact `@sqrt` and division match.
- **Threads.** Never `std.Thread.spawn` on Windows (fails under an activation
  context, see `C:\_git\CLAUDE.md`): keep the C's `CreateThread` path.
- **Headers stay C** until the end: a port must not change a struct the
  remaining C files see.
