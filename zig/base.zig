//! What every port shares: the C headers as Zig, and B3_ASSERT.
const std = @import("std");
const build_options = @import("build_options");

/// zig/box3d_c.h translated: the C structs, constants, inline functions and
/// the externs of the C files not ported yet.
pub const c = @import("c");

/// B3_ASSERT. Compiled out like the C side's (NDEBUG) unless -Dassert=true.
pub inline fn assert(ok: bool) void {
    if (build_options.assert) std.debug.assert(ok);
}

const V4 = @Vector(4, f32);

/// The C-ABI b3V32: this vector on SSE2, a {x, y, z} struct elsewhere (simd.h).
inline fn cV(v: V4) c.b3V32 {
    return if (@typeInfo(c.b3V32) == .vector) v else .{ .x = v[0], .y = v[1], .z = v[2] };
}

/// b3IntersectRayTriangle (simd.c) on the ports' 4-lane vectors.
pub fn intersectRayTriangle(start: V4, delta: V4, v1: V4, v2: V4, v3: V4) f32 {
    return c.b3IntersectRayTriangle(cV(start), cV(delta), cV(v1), cV(v2), cV(v3));
}

/// b3TestBoundsTriangleOverlap (simd.c) on the ports' 4-lane vectors.
pub fn testBoundsTriangleOverlap(center: V4, extent: V4, v1: V4, v2: V4, v3: V4) bool {
    return c.b3TestBoundsTriangleOverlap(cV(center), cV(extent), cV(v1), cV(v2), cV(v3));
}
