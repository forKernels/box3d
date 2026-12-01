//! Port of src/simd.c: the SIMD width (runtime AVX2 detection on x86) and the
//! b3V32 triangle tests used by mesh.c and height_field.c.
//!
//! b3V32 is a __m128 on SSE2 targets (simd_sse2.h, lane 3 unused) and a
//! { x, y, z } struct elsewhere (simd.h). Both are computed here on a 4-lane
//! vector with the same per-lane operations; the one that differs between the two
//! headers is negation, `0 - a` for SSE2 and `-a` for the struct.
const std = @import("std");
const builtin = @import("builtin");
const base = @import("base.zig");
const c = base.c;

const V32 = c.b3V32;
const V = @Vector(4, f32);

const arch = builtin.cpu.arch;
/// core.h: B3_SIMD_SSE2 (x86, x86-64, wasm) and B3_SIMD_HAS_WIDTH_8 (x86 only).
pub const sse2 = arch.isX86() or arch.isWasm();
pub const has_width_8 = arch.isX86();

var simd_width: c.b3AtomicInt = .{};

// cpuid/xgetbv as inline asm, as the C does: runtime dispatch to AVX2, after simdjson's isadetection.h.
fn cpuId(leaf: u32, sub_leaf: u32) [4]u32 {
    var eax: u32 = undefined;
    var ebx: u32 = undefined;
    var ecx: u32 = undefined;
    var edx: u32 = undefined;
    asm volatile ("cpuid"
        : [_] "={eax}" (eax),
          [_] "={ebx}" (ebx),
          [_] "={ecx}" (ecx),
          [_] "={edx}" (edx),
        : [_] "{eax}" (leaf),
          [_] "{ecx}" (sub_leaf),
    );
    return .{ eax, ebx, ecx, edx };
}

fn extendedControlRegister() u64 {
    var low: u32 = undefined;
    var high: u32 = undefined;
    asm volatile ("xgetbv"
        : [_] "={eax}" (low),
          [_] "={edx}" (high),
        : [_] "{ecx}" (@as(u32, 0)),
    );
    return (@as(u64, high) << 32) | low;
}

fn hasAVX2() bool {
    if (cpuId(0, 0)[0] < 7) return false;

    const osxsave_and_avx: u32 = (1 << 27) | (1 << 28);
    if ((cpuId(1, 0)[2] & osxsave_and_avx) != osxsave_and_avx) return false;

    if ((extendedControlRegister() & 6) != 6) return false;

    return (cpuId(7, 0)[1] & (1 << 5)) != 0;
}

fn detectSIMDWidth() c_int {
    if (has_width_8) return if (hasAVX2()) 8 else 4;
    return 4;
}

pub export fn b3GetSIMDWidth() c_int {
    var width = @atomicLoad(c_int, &simd_width.value, .seq_cst);
    if (width == 0) {
        width = detectSIMDWidth();
        @atomicStore(c_int, &simd_width.value, width, .seq_cst);
    }
    return width;
}

pub export fn b3IsAVX2Available() bool {
    return detectSIMDWidth() == 8;
}

pub export fn b3SetSIMDWidth(width_in: c_int) void {
    var width = width_in;
    base.assert(width == 0 or width == 4 or width == 8);
    if (width == 8 and detectSIMDWidth() != 8) width = 4;
    @atomicStore(c_int, &simd_width.value, width, .seq_cst);
}

// The b3V32 lane operations of simd_sse2.h (and simd.h's scalar ones). Masks keep
// only lanes 0..2, as the C's `movemask & 0x07`.

fn load(v: V32) V {
    return if (sse2) v else .{ v.x, v.y, v.z, 0.0 };
}

fn splat(x: f32) V {
    return @splat(x);
}

fn neg(a: V) V {
    return if (sse2) splat(0.0) - a else -a;
}

/// _mm_min_ps / b3MinV: a < b ? a : b per lane (b when either is NaN).
fn min(a: V, b: V) V {
    return @select(f32, a < b, a, b);
}

/// _mm_max_ps / b3MaxV: a > b ? a : b per lane.
fn max(a: V, b: V) V {
    return @select(f32, a > b, a, b);
}

/// SSE2: Max(-V, V). The scalar a < 0 ? -a : a gives the same bits.
fn abs(a: V) V {
    return max(splat(0.0) - a, a);
}

fn yzx(a: V) V {
    return @shuffle(f32, a, undefined, [4]i32{ 1, 2, 0, 3 });
}

fn zxy(a: V) V {
    return @shuffle(f32, a, undefined, [4]i32{ 2, 0, 1, 3 });
}

fn cross(a: V, b: V) V {
    return yzx(a) * zxy(b) - zxy(a) * yzx(b);
}

fn modifiedCross(a: V, b: V) V {
    return yzx(a) * zxy(b) + zxy(a) * yzx(b);
}

/// Sum of the first three lanes in x, y, z order, in every lane.
fn dot3(a: V, b: V) V {
    const m = a * b;
    return splat(m[0] + m[1] + m[2]);
}

fn any3(mask: @Vector(4, bool)) bool {
    return mask[0] or mask[1] or mask[2];
}

fn anyGreater3(a: V, b: V) bool {
    return any3(a > b);
}

fn anyGreaterEq3(a: V, b: V) bool {
    return any3(a >= b);
}

fn anyLess3(a: V, b: V) bool {
    return any3(a < b);
}

fn anyLessEq3(a: V, b: V) bool {
    return any3(a <= b);
}

const zero_v = splat(0.0);
const half_v = splat(0.5);
const one_v = splat(1.0);

pub export fn b3TestBoundsTriangleOverlap(nodeCenter: V32, nodeExtent: V32, vertex1_in: V32, vertex2_in: V32, vertex3_in: V32) bool {
    const center = load(nodeCenter);
    const extent = load(nodeExtent);
    const two = splat(2.0);

    // Setup triangle
    const vertex1 = load(vertex1_in) - center;
    const vertex2 = load(vertex2_in) - center;
    const vertex3 = load(vertex3_in) - center;

    // Face separation
    const triangleMin = min(vertex1, min(vertex2, vertex3));
    const triangleMax = max(vertex1, max(vertex2, vertex3));

    const separation1 = triangleMin - extent;
    const separation2 = triangleMax + extent;

    const faceSeparation = max(separation1, neg(separation2));
    if (anyGreater3(faceSeparation, zero_v)) return false;

    // SAT: Face separation
    const edge1 = vertex2 - vertex1;
    const edge2 = vertex3 - vertex2;
    const edge3 = vertex1 - vertex3;

    const normal = cross(edge1, edge2);

    const triangleSeparation = abs(dot3(normal, vertex1)) - dot3(abs(normal), extent);
    if (anyGreater3(triangleSeparation, zero_v)) return false;

    // SAT: Edge separation
    const edgeSeparation1 = (abs(cross(edge1, vertex1 + vertex3)) - abs(cross(edge1, edge3))) -
        two * modifiedCross(abs(edge1), extent);
    if (anyGreater3(edgeSeparation1, zero_v)) return false;

    const edgeSeparation2 = (abs(cross(edge2, vertex1 + vertex2)) - abs(cross(edge2, edge1))) -
        two * modifiedCross(abs(edge2), extent);
    if (anyGreater3(edgeSeparation2, zero_v)) return false;

    const edgeSeparation3 = (abs(cross(edge3, vertex2 + vertex3)) - abs(cross(edge3, edge2))) -
        two * modifiedCross(abs(edge3), extent);
    if (anyGreater3(edgeSeparation3, zero_v)) return false;

    return true;
}

pub export fn b3IntersectRayTriangle(rayStart_in: V32, rayDelta_in: V32, vertex1_in: V32, vertex2_in: V32, vertex3_in: V32) f32 {
    const rayStart = load(rayStart_in);
    const rayDelta = load(rayDelta_in);
    const vertex1 = load(vertex1_in);
    const vertex2 = load(vertex2_in);
    const vertex3 = load(vertex3_in);

    // Test if ray intersects this triangle sharing same calculations for each triangle
    {
        const edge1 = vertex3 - vertex2;
        const edge2 = vertex1 - vertex3;
        const edge3 = vertex2 - vertex1;

        const midPoint1 = half_v * (vertex2 + vertex3);
        const midPoint2 = half_v * (vertex3 + vertex1);
        const midPoint3 = half_v * (vertex1 + vertex2);

        const normal1 = cross(edge1, midPoint1 - rayStart);
        const normal2 = cross(edge2, midPoint2 - rayStart);
        const normal3 = cross(edge3, midPoint3 - rayStart);

        // B3_TRANSPOSE3: lane i of the rows below holds normal i (lane 3 repeats normal 3).
        const rows = [3]V{
            .{ normal1[0], normal2[0], normal3[0], normal3[0] },
            .{ normal1[1], normal2[1], normal3[1], normal3[1] },
            .{ normal1[2], normal2[2], normal3[2], normal3[2] },
        };

        const volumes = rows[0] * splat(rayDelta[0]) + rows[1] * splat(rayDelta[1]) + rows[2] * splat(rayDelta[2]);
        if (anyLess3(volumes, zero_v)) return 1.0;
    }

    // Compute intersection with triangle plane
    const edge1 = vertex2 - vertex1;
    const edge2 = vertex3 - vertex1;
    const normal = cross(edge1, edge2);

    const denominator = dot3(normal, rayDelta);
    if (anyGreaterEq3(denominator, zero_v)) return 1.0;

    var lambda = dot3(normal, vertex1 - rayStart) / denominator;
    if (anyLessEq3(lambda, zero_v)) return 1.0;

    lambda = min(lambda, one_v);
    return lambda[0];
}

test "b3IntersectRayTriangle hits a unit triangle at the expected fraction" {
    const v = struct {
        fn make(x: f32, y: f32, z: f32) V32 {
            return if (sse2) .{ x, y, z, 0.0 } else .{ .x = x, .y = y, .z = z };
        }
    }.make;
    // Ray straight down through the triangle in the z = 0 plane, starting at z = 2 with length 4: hit at 0.5.
    const alpha = b3IntersectRayTriangle(v(0.25, 0.25, 2.0), v(0.0, 0.0, -4.0), v(0, 0, 0), v(1, 0, 0), v(0, 1, 0));
    try std.testing.expectEqual(@as(f32, 0.5), alpha);
    // Wrong winding misses.
    try std.testing.expectEqual(@as(f32, 1.0), b3IntersectRayTriangle(v(0.25, 0.25, 2.0), v(0.0, 0.0, -4.0), v(0, 0, 0), v(0, 1, 0), v(1, 0, 0)));
    try std.testing.expect(b3TestBoundsTriangleOverlap(v(0, 0, 0), v(1, 1, 1), v(0, 0, 0), v(1, 0, 0), v(0, 1, 0)));
    try std.testing.expect(!b3TestBoundsTriangleOverlap(v(5, 5, 5), v(1, 1, 1), v(0, 0, 0), v(1, 0, 0), v(0, 1, 0)));
}
