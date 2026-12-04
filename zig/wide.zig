//! Port of src/contact_solver_wide.inl and src/convex_manifold_wide.inl. wide4.c and
//! wide8.c compile both files twice, at 4 lanes (SSE) and 8 lanes (AVX2); here they are
//! one generic over the lane width W. zig/wide4.zig and zig/wide8.zig export each width
//! under the C names (suffix W4 / W8).
//!
//! The lane operations are those of simd_sse2.h and simd_avx2.h, bit for bit, because the
//! determinism hashes see every bit:
//! - min/max are _mm_min_ps/_mm_max_ps: a < b ? a : b and a > b ? a : b, so the second
//!   operand wins on NaN. Not @min/@max, which ignore NaN.
//! - a mask is a compare result kept as float bits (all ones or all zeros per lane), blend
//!   is (mask & b) | (~mask & a), any-true is a movemask of the sign bits.
//! - negate and abs flip or clear the sign bit.
//! - a + b * c is never fused, and 1/sqrt is a divide and a sqrt: no rsqrt/rcp.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const cs = @import("contact_solver.zig");
const c = base.c;

const Vec3 = c.b3Vec3;
const HullData = c.b3HullData;

const flt_max = std.math.floatMax(f32);
const flt_epsilon = std.math.floatEps(f32);
const inf = std.math.inf(f32);
/// 1000.0f * FLT_MIN, folded in f32 as the C does.
const min_det: f32 = @as(f32, 1000.0) * std.math.floatMin(f32);

const dynamic_flag: u32 = c.b3_dynamicFlag;
const had_time_of_impact: u32 = c.b3_hadTimeOfImpact;
const sim_enable_hit_event: u32 = c.b3_simEnableHitEvent;
const sim_recycled: u32 = c.b3_simRecycled;

const max_manifold_points = c.B3_MAX_MANIFOLD_POINTS;

// Lanes with no contact, body or manifold read these (b3_zeroContact etc.).
const zero_contact = std.mem.zeroes(c.b3Contact);
const zero_manifold = std.mem.zeroes(c.b3Manifold);
const zero_body_sim = std.mem.zeroes(c.b3BodySim);
const identity_body_state: c.b3BodyState = c.b3_identityBodyState;

/// b3PrefetchRange (platform.h): every cache line of the range, then its last byte.
fn prefetchRange(address: ?*const anyopaque, byteCount: usize) void {
    // A prefetch is only a hint; skipping a null one changes nothing.
    const p: [*]const u8 = @ptrCast(address orelse return);
    var offset: usize = 0;
    while (offset < byteCount) : (offset += 64) {
        @prefetch(p + offset, .{});
    }
    @prefetch(p + byteCount - 1, .{});
}

/// The fields of T sit in declaration order with C padding.
fn hasCLayout(comptime T: type) bool {
    var offset: usize = 0;
    for (std.meta.fieldNames(T)) |name| {
        const F = @FieldType(T, name);
        offset = std.mem.alignForward(usize, offset, @alignOf(F));
        if (@offsetOf(T, name) != offset) return false;
        offset += @sizeOf(F);
    }
    return std.mem.alignForward(usize, offset, @alignOf(T)) == @sizeOf(T);
}

/// Exports the W4 or W8 C symbols of wide4.c / wide8.c.
pub fn exportAll(comptime W: comptime_int) void {
    const K = Wide(W);
    const suffix = std.fmt.comptimePrint("W{d}", .{W});
    @export(&K.getWideContactConstraintByteCount, .{ .name = "b3GetWideContactConstraintByteCount" ++ suffix });
    @export(&K.getWideMeshConstraintByteCount, .{ .name = "b3GetWideMeshConstraintByteCount" ++ suffix });
    @export(&K.getWideMeshManifoldByteCount, .{ .name = "b3GetWideMeshManifoldByteCount" ++ suffix });
    @export(&K.prepareContactsConvex, .{ .name = "b3PrepareContacts_Convex" ++ suffix });
    @export(&K.prepareContactsMeshWide, .{ .name = "b3PrepareContacts_MeshWide" ++ suffix });
    @export(&K.warmStartContactsConvex, .{ .name = "b3WarmStartContacts_Convex" ++ suffix });
    @export(&K.pushContactsConvex, .{ .name = "b3PushContacts_Convex" ++ suffix });
    @export(&K.solveContactsConvex, .{ .name = "b3SolveContacts_Convex" ++ suffix });
    @export(&K.applyRestitutionConvex, .{ .name = "b3ApplyRestitution_Convex" ++ suffix });
    @export(&K.storeImpulsesConvex, .{ .name = "b3StoreImpulses_Convex" ++ suffix });
    @export(&K.warmStartContactsMeshWide, .{ .name = "b3WarmStartContacts_MeshWide" ++ suffix });
    @export(&K.pushContactsMeshWide, .{ .name = "b3PushContacts_MeshWide" ++ suffix });
    @export(&K.solveContactsMeshWide, .{ .name = "b3SolveContacts_MeshWide" ++ suffix });
    @export(&K.applyRestitutionMeshWide, .{ .name = "b3ApplyRestitution_MeshWide" ++ suffix });
    @export(&K.storeImpulsesMeshWide, .{ .name = "b3StoreImpulses_MeshWide" ++ suffix });
    @export(&K.computeSeparatingAxis, .{ .name = "b3ComputeSeparatingAxis" ++ suffix });
}

pub fn Wide(comptime W: comptime_int) type {
    if (W != 4 and W != 8) @compileError("B3_SIMD_WIDTH must be 4 or 8");

    return struct {
        // ---------------------------------------------------------------------------------
        // Lane operations (simd_sse2.h b3*W4, simd_avx2.h b3*W8, simd.h b3*VW)

        const FloatW = @Vector(W, f32);
        const Bits = @Vector(W, u32);
        const IntW = @Vector(W, c_int);

        /// B3_WIDE_ALIGNMENT
        const alignment = 4 * W;

        const zero: FloatW = @splat(0.0);
        const sign_bit: Bits = @splat(0x8000_0000);

        fn splat(x: f32) FloatW {
            return @splat(x);
        }

        fn load(p: [*]const f32) FloatW {
            return p[0..W].*;
        }

        fn store(p: [*]f32, a: FloatW) void {
            p[0..W].* = a;
        }

        fn bits(a: FloatW) Bits {
            return @bitCast(a);
        }

        fn fromBits(b: Bits) FloatW {
            return @bitCast(b);
        }

        fn maskFrom(condition: @Vector(W, bool)) FloatW {
            return fromBits(@select(u32, condition, @as(Bits, @splat(0xffff_ffff)), @as(Bits, @splat(0))));
        }

        fn neg(a: FloatW) FloatW {
            return fromBits(bits(a) ^ sign_bit);
        }

        fn abs(a: FloatW) FloatW {
            return fromBits(bits(a) & ~sign_bit);
        }

        /// a + b * c
        fn mulAdd(a: FloatW, b: FloatW, c_: FloatW) FloatW {
            return a + b * c_;
        }

        fn min(a: FloatW, b: FloatW) FloatW {
            return @select(f32, a < b, a, b);
        }

        fn max(a: FloatW, b: FloatW) FloatW {
            return @select(f32, a > b, a, b);
        }

        fn andW(a: FloatW, b: FloatW) FloatW {
            return fromBits(bits(a) & bits(b));
        }

        fn orW(a: FloatW, b: FloatW) FloatW {
            return fromBits(bits(a) | bits(b));
        }

        fn greaterThan(a: FloatW, b: FloatW) FloatW {
            return maskFrom(a > b);
        }

        fn lessThan(a: FloatW, b: FloatW) FloatW {
            return maskFrom(a < b);
        }

        /// Lanes where either body index is 0 (static): selects the static softness.
        fn softMask(indexA: *const [W]c_int, indexB: *const [W]c_int) FloatW {
            const zero_i: IntW = @splat(0);
            return orW(maskFrom(@as(IntW, indexA.*) == zero_i), maskFrom(@as(IntW, indexB.*) == zero_i));
        }

        /// Every lane compares equal to 0.0 (so -0.0 counts as zero).
        fn allZero(a: FloatW) bool {
            return @reduce(.And, a == zero);
        }

        /// movemask != 0: any lane with its sign bit set.
        fn anyTrue(mask: FloatW) bool {
            return @reduce(.Or, (bits(mask) & sign_bit) != @as(Bits, @splat(0)));
        }

        /// mask ? b : a per lane, bitwise.
        fn blend(a: FloatW, b: FloatW, mask: FloatW) FloatW {
            return fromBits((bits(mask) & bits(b)) | (~bits(mask) & bits(a)));
        }

        /// One lane, picked at run time (a vector can only be indexed at run time as an array).
        fn laneOf(v: FloatW, lane: usize) f32 {
            const lanes: [W]f32 = v;
            return lanes[lane];
        }

        fn intsToFloat(v: *const [W]c_int) FloatW {
            return @floatFromInt(@as(IntW, v.*));
        }

        /// Replaces the low bitCount mantissa bits of each lane with baseIndex + lane. The value
        /// must be positive so the embedded index sorts with the value; ties fall to the lower index.
        fn embedIndex(value: FloatW, baseIndex: c_int, comptime bitCount: comptime_int) FloatW {
            const mask: u32 = (1 << bitCount) - 1;
            const index = @as(Bits, @splat(@bitCast(baseIndex))) +% std.simd.iota(u32, W);
            return fromBits((bits(value) & @as(Bits, @splat(~mask))) | index);
        }

        /// Recovers the index embedded by embedIndex from the lane holding the minimum. The
        /// reduction keeps the operand order of b3MinIndexW4 / b3MinIndexW8.
        fn minIndex(a: FloatW, comptime bitCount: comptime_int) c_int {
            const V4 = @Vector(4, f32);
            const min4 = struct {
                fn f(x: V4, y: V4) V4 {
                    return @select(f32, x < y, x, y);
                }
            }.f;
            const swap_pairs = [4]i32{ 1, 0, 3, 2 }; // _MM_SHUFFLE( 2, 3, 0, 1 )
            const swap_halves = [4]i32{ 2, 3, 0, 1 }; // _MM_SHUFFLE( 1, 0, 3, 2 )

            var m: V4 = undefined;
            if (W == 8) {
                m = min4(@shuffle(f32, a, undefined, [4]i32{ 0, 1, 2, 3 }), @shuffle(f32, a, undefined, [4]i32{ 4, 5, 6, 7 }));
                m = min4(@shuffle(f32, m, undefined, swap_pairs), m);
                m = min4(@shuffle(f32, m, undefined, swap_halves), m);
            } else {
                m = min4(a, @shuffle(f32, a, undefined, swap_pairs));
                m = min4(m, @shuffle(f32, m, undefined, swap_halves));
            }
            const lane0: u32 = @bitCast(m[0]);
            return @intCast(lane0 & ((1 << bitCount) - 1));
        }

        // _mm_unpacklo_ps / _mm_unpackhi_ps, within each 128-bit half.
        fn unpackLo(a: FloatW, b: FloatW) FloatW {
            const mask = if (W == 8) [8]i32{ 0, ~@as(i32, 0), 1, ~@as(i32, 1), 4, ~@as(i32, 4), 5, ~@as(i32, 5) } else [4]i32{ 0, ~@as(i32, 0), 1, ~@as(i32, 1) };
            return @shuffle(f32, a, b, mask);
        }

        fn unpackHi(a: FloatW, b: FloatW) FloatW {
            const mask = if (W == 8) [8]i32{ 2, ~@as(i32, 2), 3, ~@as(i32, 3), 6, ~@as(i32, 6), 7, ~@as(i32, 7) } else [4]i32{ 2, ~@as(i32, 2), 3, ~@as(i32, 3) };
            return @shuffle(f32, a, b, mask);
        }

        /// b3TransposeW4 / b3TransposeW8: column k holds lane k of every row. Same shuffles as the C.
        fn transpose(r: [W]FloatW) [W]FloatW {
            if (W == 4) {
                const t0 = unpackLo(r[0], r[2]);
                const t1 = unpackLo(r[1], r[3]);
                const t2 = unpackHi(r[0], r[2]);
                const t3 = unpackHi(r[1], r[3]);
                return .{ unpackLo(t0, t1), unpackHi(t0, t1), unpackLo(t2, t3), unpackHi(t2, t3) };
            }

            const t0 = unpackLo(r[0], r[1]);
            const t1 = unpackHi(r[0], r[1]);
            const t2 = unpackLo(r[2], r[3]);
            const t3 = unpackHi(r[2], r[3]);
            const t4 = unpackLo(r[4], r[5]);
            const t5 = unpackHi(r[4], r[5]);
            const t6 = unpackLo(r[6], r[7]);
            const t7 = unpackHi(r[6], r[7]);

            // _mm256_shuffle_ps with _MM_SHUFFLE( 1, 0, 1, 0 ) and _MM_SHUFFLE( 3, 2, 3, 2 )
            const lo = [8]i32{ 0, 1, ~@as(i32, 0), ~@as(i32, 1), 4, 5, ~@as(i32, 4), ~@as(i32, 5) };
            const hi = [8]i32{ 2, 3, ~@as(i32, 2), ~@as(i32, 3), 6, 7, ~@as(i32, 6), ~@as(i32, 7) };
            const tt0 = @shuffle(f32, t0, t2, lo);
            const tt1 = @shuffle(f32, t0, t2, hi);
            const tt2 = @shuffle(f32, t1, t3, lo);
            const tt3 = @shuffle(f32, t1, t3, hi);
            const tt4 = @shuffle(f32, t4, t6, lo);
            const tt5 = @shuffle(f32, t4, t6, hi);
            const tt6 = @shuffle(f32, t5, t7, lo);
            const tt7 = @shuffle(f32, t5, t7, hi);

            // _mm256_permute2f128_ps with 0x20 (low halves) and 0x31 (high halves)
            const low = [8]i32{ 0, 1, 2, 3, ~@as(i32, 0), ~@as(i32, 1), ~@as(i32, 2), ~@as(i32, 3) };
            const high = [8]i32{ 4, 5, 6, 7, ~@as(i32, 4), ~@as(i32, 5), ~@as(i32, 6), ~@as(i32, 7) };
            return .{
                @shuffle(f32, tt0, tt4, low),
                @shuffle(f32, tt1, tt5, low),
                @shuffle(f32, tt2, tt6, low),
                @shuffle(f32, tt3, tt7, low),
                @shuffle(f32, tt0, tt4, high),
                @shuffle(f32, tt1, tt5, high),
                @shuffle(f32, tt2, tt6, high),
                @shuffle(f32, tt3, tt7, high),
            };
        }

        /// One row per lane: W floats from each pointer, offset floats in.
        fn loadRows(p: *const [W][*]const f32, offset: usize) [W]FloatW {
            var rows: [W]FloatW = undefined;
            inline for (0..W) |lane| rows[lane] = load(p[lane] + offset);
            return rows;
        }

        const Vec3W = struct { X: FloatW, Y: FloatW, Z: FloatW };

        fn loadV(x: [*]const f32, y: [*]const f32, z: [*]const f32) Vec3W {
            return .{ .X = load(x), .Y = load(y), .Z = load(z) };
        }

        fn storeV(x: [*]f32, y: [*]f32, z: [*]f32, v: Vec3W) void {
            store(x, v.X);
            store(y, v.Y);
            store(z, v.Z);
        }

        fn splatV(v: Vec3) Vec3W {
            return .{ .X = splat(v.x), .Y = splat(v.y), .Z = splat(v.z) };
        }

        fn negV(a: Vec3W) Vec3W {
            return .{ .X = neg(a.X), .Y = neg(a.Y), .Z = neg(a.Z) };
        }

        /// s * a
        fn mulSV(s: FloatW, a: Vec3W) Vec3W {
            return .{ .X = s * a.X, .Y = s * a.Y, .Z = s * a.Z };
        }

        /// a - s * b
        fn mulSubSV(a: Vec3W, s: FloatW, b: Vec3W) Vec3W {
            return .{ .X = a.X - s * b.X, .Y = a.Y - s * b.Y, .Z = a.Z - s * b.Z };
        }

        /// a + s * b
        fn mulAddSV(a: Vec3W, s: FloatW, b: Vec3W) Vec3W {
            return .{ .X = a.X + s * b.X, .Y = a.Y + s * b.Y, .Z = a.Z + s * b.Z };
        }

        fn subV(a: Vec3W, b: Vec3W) Vec3W {
            return .{ .X = a.X - b.X, .Y = a.Y - b.Y, .Z = a.Z - b.Z };
        }

        fn addV(a: Vec3W, b: Vec3W) Vec3W {
            return .{ .X = a.X + b.X, .Y = a.Y + b.Y, .Z = a.Z + b.Z };
        }

        fn dot(a: Vec3W, b: Vec3W) FloatW {
            return (a.X * b.X + a.Y * b.Y) + a.Z * b.Z;
        }

        fn cross(a: Vec3W, b: Vec3W) Vec3W {
            return .{
                .X = a.Y * b.Z - a.Z * b.Y,
                .Y = a.Z * b.X - a.X * b.Z,
                .Z = a.X * b.Y - a.Y * b.X,
            };
        }

        // ---------------------------------------------------------------------------------
        // contact_solver_wide.inl

        const Vec2W = struct { x: FloatW, y: FloatW };
        const QuatW = struct { V: Vec3W, S: FloatW };
        const SymMatrix2W = struct { cxx: FloatW, cxy: FloatW, cyy: FloatW };
        const SymMatrix3W = struct { cxx: FloatW, cxy: FloatW, cxz: FloatW, cyy: FloatW, cyz: FloatW, czz: FloatW };
        const Matrix3W = struct { cx: Vec3W, cy: Vec3W, cz: Vec3W };

        /// m * a
        fn mulMV2(m: SymMatrix2W, a: Vec2W) Vec2W {
            return .{
                .x = m.cxx * a.x + m.cxy * a.y,
                .y = m.cxy * a.x + m.cyy * a.y,
            };
        }

        /// m * a, summed right to left as the C does.
        fn mulMV(m: SymMatrix3W, a: Vec3W) Vec3W {
            return .{
                .X = m.cxx * a.X + (m.cxy * a.Y + m.cxz * a.Z),
                .Y = m.cxy * a.X + (m.cyy * a.Y + m.cyz * a.Z),
                .Z = m.cxz * a.X + (m.cyz * a.Y + m.czz * a.Z),
            };
        }

        /// a - m * b
        fn mulSubMV(a: Vec3W, m: SymMatrix3W, b: Vec3W) Vec3W {
            const p = mulMV(m, b);
            return .{ .X = a.X - p.X, .Y = a.Y - p.Y, .Z = a.Z - p.Z };
        }

        /// a + m * b
        fn mulAddMV(a: Vec3W, m: SymMatrix3W, b: Vec3W) Vec3W {
            const p = mulMV(m, b);
            return .{ .X = a.X + p.X, .Y = a.Y + p.Y, .Z = a.Z + p.Z };
        }

        fn invRotateVector(q: QuatW, a: Vec3W) Vec3W {
            var t = cross(q.V, a);
            t = .{ .X = t.X + t.X, .Y = t.Y + t.Y, .Z = t.Z + t.Z };
            const u = cross(q.V, t);
            return .{
                .X = (a.X - q.S * t.X) + u.X,
                .Y = (a.Y - q.S * t.Y) + u.Y,
                .Z = (a.Z - q.S * t.Z) + u.Z,
            };
        }

        // Soft contact constraints with sub-stepping support
        // Uses fixed anchors for Jacobians for better behavior on rolling shapes (circles & capsules)
        // http://mmacklin.com/smallsteps.pdf
        // https://box2d.org/files/ErinCatto_SoftConstraints_GDC2011.pdf

        const ContactConstraintPointWide = struct {
            anchorAs: Vec3W,
            anchorBs: Vec3W,
            baseSeparations: FloatW,
            normalImpulses: FloatW,
            totalNormalImpulses: FloatW,
            normalMasses: FloatW,
            leverArms: FloatW,
            relativeVelocities: FloatW,
            restitutionImpulses: FloatW,
        };

        const ContactManifoldWide = struct {
            normal: Vec3W align(alignment),

            tangent1: Vec3W,
            tangent2: Vec3W,

            // Friction centers
            centerA: Vec3W,
            centerB: Vec3W,
            twistMass: FloatW,
            twistImpulse: FloatW,
            tangentMass: SymMatrix2W,
            frictionImpulse: Vec2W,
            rollingImpulse: Vec3W,
            rollingMask: FloatW,
            tangentVelocity1: FloatW,
            tangentVelocity2: FloatW,

            // Aligned like the vectors so Zig keeps it where the C has it, before the points.
            pointCount: c_int align(alignment),

            points: [max_manifold_points]ContactConstraintPointWide,
        };

        /// Solves one contact per lane. The non-vector fields are aligned like the vectors so
        /// Zig keeps them in the C order (each is a whole number of vector widths in the C too).
        const ContactConstraintWide = struct {
            // These are base 1
            indexA: [W]c_int align(alignment),
            indexB: [W]c_int align(alignment),

            contacts: [W]?*c.b3Contact align(alignment),

            invMassA: FloatW,
            invMassB: FloatW,
            invIA: SymMatrix3W,
            invIB: SymMatrix3W,
            rollingMass: SymMatrix3W,
            friction: FloatW,
            rollingResistance: FloatW,
            restitution: FloatW,

            manifoldCount: c_int align(alignment),
        };

        const ConvexConstraintWide = struct {
            base: ContactConstraintWide,
            manifold: ContactManifoldWide,
        };

        comptime {
            // Vectors cannot sit in an extern struct, so these are Zig structs checked to have the
            // C layout: fields in declaration order, sizes as sizeof in wide4.c / wide8.c.
            for (.{ Vec3W, Vec2W, QuatW, SymMatrix2W, SymMatrix3W, Matrix3W, ContactConstraintPointWide, ContactManifoldWide, ContactConstraintWide, ConvexConstraintWide }) |T| {
                if (!hasCLayout(T)) @compileError("Zig reordered the fields of " ++ @typeName(T));
            }
            std.debug.assert(@sizeOf(ContactConstraintWide) == if (W == 8) 896 else 448);
            std.debug.assert(@sizeOf(ContactManifoldWide) == if (W == 8) 2592 else 1296);
            std.debug.assert(@sizeOf(ConvexConstraintWide) == if (W == 8) 3488 else 1744);
        }

        fn getWideContactConstraintByteCount() callconv(.c) c_int {
            return @sizeOf(ConvexConstraintWide);
        }

        fn getWideMeshConstraintByteCount() callconv(.c) c_int {
            return @sizeOf(ContactConstraintWide);
        }

        fn getWideMeshManifoldByteCount() callconv(.c) c_int {
            return @sizeOf(ContactManifoldWide);
        }

        /// Wide version of b3BodyState
        const BodyStateW = struct {
            v: Vec3W,
            w: Vec3W,
            dp: Vec3W,
            dq: QuatW,
        };

        comptime {
            std.debug.assert(@sizeOf(c.b3BodyState) == 64);
            std.debug.assert(@offsetOf(c.b3BodyState, "linearVelocity") == 0 and @offsetOf(c.b3BodyState, "angularVelocity") == 16);
            std.debug.assert(@offsetOf(c.b3BodyState, "deltaPosition") == 32 and @offsetOf(c.b3BodyState, "deltaRotation") == 48);
        }

        /// Loads each lane's body state as rows of floats and transposes them. Indices are base 1, 0 for null.
        fn gatherBodies(states: [*]const c.b3BodyState, indices: *const [W]c_int) BodyStateW {
            var p: [W][*]const f32 = undefined;
            inline for (0..W) |lane| {
                const index = indices[lane];
                p[lane] = @ptrCast(if (index == 0) &identity_body_state else &states[@intCast(index - 1)]);
            }

            var s: BodyStateW = undefined;
            if (W == 8) {
                const a = transpose(loadRows(&p, 0));
                s.v = .{ .X = a[0], .Y = a[1], .Z = a[2] };
                s.w = .{ .X = a[4], .Y = a[5], .Z = a[6] };
                const b = transpose(loadRows(&p, 8));
                s.dp = .{ .X = b[0], .Y = b[1], .Z = b[2] };
                s.dq = .{ .V = .{ .X = b[4], .Y = b[5], .Z = b[6] }, .S = b[7] };
            } else {
                const v = transpose(loadRows(&p, 0));
                s.v = .{ .X = v[0], .Y = v[1], .Z = v[2] };
                const w = transpose(loadRows(&p, 4));
                s.w = .{ .X = w[0], .Y = w[1], .Z = w[2] };
                const dp = transpose(loadRows(&p, 8));
                s.dp = .{ .X = dp[0], .Y = dp[1], .Z = dp[2] };
                const dq = transpose(loadRows(&p, 12));
                s.dq = .{ .V = .{ .X = dq[0], .Y = dq[1], .Z = dq[2] }, .S = dq[3] };
            }
            return s;
        }

        /// The velocity floats of a dynamic body, or null for a null index or a non-dynamic body.
        fn velocityTarget(states: [*]c.b3BodyState, index: c_int) ?[*]f32 {
            // Indices are 0 for null
            if (index == 0) return null;
            const state = &states[@intCast(index - 1)];
            if ((state.flags & dynamic_flag) == 0) return null;
            return @ptrCast(state);
        }

        /// This writes only the velocities back to the solver bodies (and zeros their padding).
        fn scatterBodies(states: [*]c.b3BodyState, indices: *const [W]c_int, body: *const BodyStateW) void {
            // I don't use any dummy body in the body array because this will lead to multithreaded sharing and the
            // associated cache flushing.
            if (W == 8) {
                const vw = transpose(.{ body.v.X, body.v.Y, body.v.Z, zero, body.w.X, body.w.Y, body.w.Z, zero });
                inline for (0..W) |lane| {
                    if (velocityTarget(states, indices[lane])) |p| store(p, vw[lane]);
                }
            } else {
                const v = transpose(.{ body.v.X, body.v.Y, body.v.Z, zero });
                const w = transpose(.{ body.w.X, body.w.Y, body.w.Z, zero });
                inline for (0..W) |lane| {
                    if (velocityTarget(states, indices[lane])) |p| {
                        store(p, v[lane]);
                        store(p + 4, w[lane]);
                    }
                }
            }
        }

        fn gatherVec3(vectors: *const [W]Vec3) Vec3W {
            var out: Vec3W = undefined;
            inline for (0..W) |lane| {
                out.X[lane] = vectors[lane].x;
                out.Y[lane] = vectors[lane].y;
                out.Z[lane] = vectors[lane].z;
            }
            return out;
        }

        fn gatherMatrix(matrices: *const [W]c.b3Matrix3) Matrix3W {
            var cx: [W]Vec3 = undefined;
            var cy: [W]Vec3 = undefined;
            var cz: [W]Vec3 = undefined;
            for (matrices, 0..) |m, lane| {
                cx[lane] = m.cx;
                cy[lane] = m.cy;
                cz[lane] = m.cz;
            }
            return .{ .cx = gatherVec3(&cx), .cy = gatherVec3(&cy), .cz = gatherVec3(&cz) };
        }

        /// B3_GATHER_LANES: one float field of each lane.
        fn gatherField(lanes: anytype, comptime field: []const u8) FloatW {
            var out: FloatW = undefined;
            inline for (0..W) |lane| out[lane] = @field(lanes[lane], field);
            return out;
        }

        /// The symmetric part of each lane's world inverse inertia (b3GatherInvInertiaW). The
        /// C transposes rows of the matrix; the lanes get the same floats.
        fn gatherInvInertia(simLanes: *const [W]*const c.b3BodySim) SymMatrix3W {
            var m: SymMatrix3W = undefined;
            inline for (0..W) |lane| {
                const i = &simLanes[lane].invInertiaWorld;
                m.cxx[lane] = i.cx.x;
                m.cxy[lane] = i.cx.y;
                m.cxz[lane] = i.cx.z;
                m.cyy[lane] = i.cy.y;
                m.cyz[lane] = i.cy.z;
                m.czz[lane] = i.cz.z;
            }
            return m;
        }

        fn addSym(a: SymMatrix3W, b: SymMatrix3W) SymMatrix3W {
            return .{
                .cxx = a.cxx + b.cxx,
                .cxy = a.cxy + b.cxy,
                .cxz = a.cxz + b.cxz,
                .cyy = a.cyy + b.cyy,
                .cyz = a.cyz + b.cyz,
                .czz = a.czz + b.czz,
            };
        }

        fn invertSym(m: SymMatrix3W) SymMatrix3W {
            const cxx = m.cyy * m.czz - m.cyz * m.cyz;
            const cxy = m.cxz * m.cyz - m.cxy * m.czz;
            const cxz = m.cxy * m.cyz - m.cxz * m.cyy;
            const cyy = m.cxx * m.czz - m.cxz * m.cxz;
            const cyz = m.cxy * m.cxz - m.cxx * m.cyz;
            const czz = m.cxx * m.cyy - m.cxy * m.cxy;

            const det = m.cxx * cxx + (m.cxy * cxy + m.cxz * cxz);
            const valid = greaterThan(abs(det), splat(min_det));
            const invDet = blend(zero, splat(1.0) / det, valid);

            return .{
                .cxx = invDet * cxx,
                .cxy = invDet * cxy,
                .cxz = invDet * cxz,
                .cyy = invDet * cyy,
                .cyz = invDet * cyz,
                .czz = invDet * czz,
            };
        }

        fn perp(a: Vec3W) Vec3W {
            const half = splat(0.5);
            const mask = orW(lessThan(a.X, neg(half)), greaterThan(a.X, half));

            const p: Vec3W = .{
                .X = blend(zero, a.Y, mask),
                .Y = blend(a.Z, neg(a.X), mask),
                .Z = blend(neg(a.Y), zero, mask),
            };

            const lengthSquared = dot(p, p);
            const valid = greaterThan(lengthSquared, splat(min_det));
            const s = blend(zero, splat(1.0) / @sqrt(lengthSquared), valid);
            return mulSV(s, p);
        }

        /// The contiguous manifold array that trails the constraint.
        fn manifoldsOf(cw: *ContactConstraintWide) [*]ContactManifoldWide {
            return @ptrCast(@as([*]ContactConstraintWide, @ptrCast(cw)) + 1);
        }

        /// fixedManifoldCount is 1 to indicate a convex contact with one manifold.
        fn getConstraint(base_: ?*anyopaque, manifoldStarts: [*c]const c_int, index: c_int, fixedManifoldCount: c_int) [*c]ContactConstraintWide {
            const bytes: [*c]u8 = @ptrCast(base_);
            const i: usize = @intCast(index);
            if (fixedManifoldCount > 0) {
                const stride = @sizeOf(ContactConstraintWide) + @as(usize, @intCast(fixedManifoldCount)) * @sizeOf(ContactManifoldWide);
                return @ptrCast(@alignCast(bytes + i * stride));
            }

            const manifoldOffset: usize = @intCast(manifoldStarts[i] - manifoldStarts[0]);
            const offset = i * @sizeOf(ContactConstraintWide) + manifoldOffset * @sizeOf(ContactManifoldWide);
            return @ptrCast(@alignCast(bytes + offset));
        }

        fn nextConstraint(cw: [*c]ContactConstraintWide, manifoldCount: c_int) [*c]ContactConstraintWide {
            const bytes: [*c]u8 = @ptrCast(cw);
            const size = @sizeOf(ContactConstraintWide) + @as(usize, @intCast(manifoldCount)) * @sizeOf(ContactManifoldWide);
            return @ptrCast(@alignCast(bytes + size));
        }

        // m * a with the same operation order as b3MulMV
        fn mulFullMV(m: Matrix3W, a: Vec3W) Vec3W {
            return .{
                .X = (m.cx.X * a.X + m.cy.X * a.Y) + m.cz.X * a.Z,
                .Y = (m.cx.Y * a.X + m.cy.Y * a.Y) + m.cz.Y * a.Z,
                .Z = (m.cx.Z * a.X + m.cy.Z * a.Y) + m.cz.Z * a.Z,
            };
        }

        // Contact constraint data is stored in a heterogious stream. Constraints followed by an array of constraint manifolds.
        // [c1 m11 m12 c2 m21 c3 m31 m32 m33 ... ]
        fn prepareConstraint(cw: *ContactConstraintWide, contacts: *const [W]?*c.b3Contact, manifoldCount: c_int, context: *c.b3StepContext, warmStartScale: FloatW) bool {
            const sims = context.sims;
            const staticSims = context.staticSims;
            const states = context.states;

            const oneW = splat(1.0);
            const twoW = splat(2.0);
            const invTau = splat(1.0 / cs.speculativeDistance());
            const minFrictionWeight = splat(c.B3_MIN_FRICTION_WEIGHT);
            const minDet = splat(min_det);
            const separationLimit = splat(cs.toiRigidSeparationLimit());

            var contactLanes: [W]*const c.b3Contact = undefined;
            var simLanesA: [W]*const c.b3BodySim = undefined;
            var simLanesB: [W]*const c.b3BodySim = undefined;
            var manifoldCounts: [W]c_int = undefined;
            var hitEventLanes: u32 = 0;
            var separationFloors: [W]f32 = undefined;
            var maxManifoldCount: c_int = 0;

            // Per lane data for recycled contacts (b3RecycleLane). The narrow phase deferred the
            // separation update to here. See b3UpdateRecycledManifolds. The math must match exactly for determinism.
            var recycleMatricesA: [W]c.b3Matrix3 = undefined;
            var recycleMatricesB: [W]c.b3Matrix3 = undefined;
            var recycleDCs: [W]Vec3 = undefined;
            var recycledLanes: [W]c_int = undefined;
            var anyRecycled = false;

            for (0..W) |lane| {
                cw.contacts[lane] = contacts[lane];

                if (contacts[lane]) |contact| {
                    const indexA = c.b3DecodeAwakeIndex(contact.encodedBodySimA);
                    const indexB = c.b3DecodeAwakeIndex(contact.encodedBodySimB);

                    cw.indexA[lane] = indexA + 1;
                    cw.indexB[lane] = indexB + 1;
                    manifoldCounts[lane] = contact.manifoldCount;

                    if ((contact.flags & sim_recycled) != 0) {
                        // Contacts in the constraint graph only have awake and static bodies
                        const encodedA = contact.encodedBodySimA;
                        const encodedB = contact.encodedBodySimB;
                        base.assert(encodedA >= 0 or c.b3IsStaticSimIndex(encodedA));
                        base.assert(encodedB >= 0 or c.b3IsStaticSimIndex(encodedB));
                        const bodySimA: *const c.b3BodySim = if (encodedA >= 0) sims + @as(usize, @intCast(encodedA)) else staticSims + @as(usize, @intCast(-encodedA - 2));
                        const bodySimB: *const c.b3BodySim = if (encodedB >= 0) sims + @as(usize, @intCast(encodedB)) else staticSims + @as(usize, @intCast(-encodedB - 2));

                        const dqA = c.b3MulQuat(bodySimA.transform.q, c.b3Conjugate(contact.cachedRotationA));
                        const dqB = c.b3MulQuat(bodySimB.transform.q, c.b3Conjugate(contact.cachedRotationB));
                        recycleMatricesA[lane] = c.b3MakeMatrixFromQuat(dqA);
                        recycleMatricesB[lane] = c.b3MakeMatrixFromQuat(dqB);

                        // Minimize round-off
                        recycleDCs[lane] = c.b3SubPos(bodySimB.center, bodySimA.center);

                        recycledLanes[lane] = 1;
                        anyRecycled = true;
                        contact.flags &= ~sim_recycled;
                    } else {
                        recycleMatricesA[lane] = c.b3Mat3_zero;
                        recycleMatricesB[lane] = c.b3Mat3_zero;
                        recycleDCs[lane] = c.b3Vec3_zero;
                        recycledLanes[lane] = 0;
                    }

                    contactLanes[lane] = contact;
                    simLanesA[lane] = if (indexA == c.B3_NULL_INDEX) &zero_body_sim else sims + @as(usize, @intCast(indexA));
                    simLanesB[lane] = if (indexB == c.B3_NULL_INDEX) &zero_body_sim else sims + @as(usize, @intCast(indexB));
                    if ((contact.flags & sim_enable_hit_event) != 0) hitEventLanes |= @as(u32, 1) << @intCast(lane);

                    // When a body has a TOI event, we make the contact rigid by putting it slightly into the speculative band.
                    const simFlags = simLanesA[lane].flags | simLanesB[lane].flags;
                    separationFloors[lane] = if ((simFlags & had_time_of_impact) != 0) cs.toiRigidSeparation() else -flt_max;
                    maxManifoldCount = c.b3MaxInt(maxManifoldCount, contact.manifoldCount);
                } else {
                    cw.indexA[lane] = 0;
                    cw.indexB[lane] = 0;
                    manifoldCounts[lane] = 0;

                    contactLanes[lane] = &zero_contact;
                    simLanesA[lane] = &zero_body_sim;
                    simLanesB[lane] = &zero_body_sim;
                    separationFloors[lane] = -flt_max;
                    recycleMatricesA[lane] = c.b3Mat3_zero;
                    recycleMatricesB[lane] = c.b3Mat3_zero;
                    recycleDCs[lane] = c.b3Vec3_zero;
                    recycledLanes[lane] = 0;
                }
            }

            var recycleMatrixA = std.mem.zeroes(Matrix3W);
            var recycleMatrixB = std.mem.zeroes(Matrix3W);
            var recycleDC = std.mem.zeroes(Vec3W);
            var recycledMask = zero;
            if (anyRecycled) {
                recycleMatrixA = gatherMatrix(&recycleMatricesA);
                recycleMatrixB = gatherMatrix(&recycleMatricesB);
                recycleDC = gatherVec3(&recycleDCs);
                recycledMask = greaterThan(intsToFloat(&recycledLanes), zero);
            }

            const separationFloor: FloatW = separationFloors;

            // B3_VALIDATE( maxManifoldCount == manifoldCount );
            cw.manifoldCount = manifoldCount;

            const mA = gatherField(&simLanesA, "invMass");
            const mB = gatherField(&simLanesB, "invMass");
            const iA = gatherInvInertia(&simLanesA);
            const iB = gatherInvInertia(&simLanesB);
            cw.invMassA = mA;
            cw.invMassB = mB;
            cw.invIA = iA;
            cw.invIB = iB;

            cw.friction = gatherField(&contactLanes, "friction");
            cw.rollingResistance = gatherField(&contactLanes, "rollingResistance");
            cw.restitution = gatherField(&contactLanes, "restitution");
            var tangentVelocities: [W]Vec3 = undefined;
            for (contactLanes, 0..) |contact, lane| tangentVelocities[lane] = contact.tangentVelocity;
            const tangentVelocity = gatherVec3(&tangentVelocities);

            const invIAB = addSym(iA, iB);
            if (allZero(cw.rollingResistance) == false) {
                cw.rollingMass = invertSym(invIAB);
            } else {
                cw.rollingMass = .{ .cxx = zero, .cxy = zero, .cxz = zero, .cyy = zero, .cyz = zero, .czz = zero };
            }

            const rollingResistanceMask = greaterThan(cw.rollingResistance, zero);

            const manifolds = manifoldsOf(cw);
            for (0..@intCast(manifoldCount)) |manifoldIndex| {
                const cm = &manifolds[manifoldIndex];

                var manifoldLanes: [W]*const c.b3Manifold = undefined;
                var activeLanes: [W]c_int = undefined;
                var pointCounts: [W]c_int = undefined;
                var pointCount: c_int = 0;
                for (0..W) |lane| {
                    if (manifoldIndex < manifoldCounts[lane]) {
                        const manifold: *const c.b3Manifold = contactLanes[lane].manifolds + manifoldIndex;
                        manifoldLanes[lane] = manifold;
                        activeLanes[lane] = 1;
                        pointCounts[lane] = manifold.pointCount;
                    } else {
                        manifoldLanes[lane] = &zero_manifold;
                        activeLanes[lane] = 0;
                        pointCounts[lane] = 0;
                    }

                    pointCount = c.b3MaxInt(pointCount, pointCounts[lane]);
                }

                // B3_VALIDATE( 0 <= pointCount && pointCount <= B3_MAX_MANIFOLD_POINTS );
                cm.pointCount = pointCount;
                cm.rollingMask = andW(rollingResistanceMask, greaterThan(intsToFloat(&activeLanes), zero));

                // The C transposes rows of b3Manifold { normal, twistImpulse, frictionImpulse, rollingImpulse };
                // the lanes get the same floats.
                var normals: [W]Vec3 = undefined;
                var frictionImpulses: [W]Vec3 = undefined;
                var rollingImpulses: [W]Vec3 = undefined;
                for (manifoldLanes, 0..) |manifold, lane| {
                    normals[lane] = manifold.normal;
                    frictionImpulses[lane] = manifold.frictionImpulse;
                    rollingImpulses[lane] = manifold.rollingImpulse;
                }
                const normal = gatherVec3(&normals);
                const frictionImpulse = gatherVec3(&frictionImpulses);
                const rollingImpulse = gatherVec3(&rollingImpulses);
                const twistImpulse = gatherField(&manifoldLanes, "twistImpulse");

                const tangent1 = perp(normal);
                const tangent2 = cross(tangent1, normal);
                cm.normal = normal;
                cm.tangent1 = tangent1;
                cm.tangent2 = tangent2;
                cm.tangentVelocity1 = dot(tangentVelocity, tangent1);
                cm.tangentVelocity2 = dot(tangentVelocity, tangent2);

                cm.twistImpulse = warmStartScale * twistImpulse;
                cm.rollingImpulse.X = blend(zero, warmStartScale * rollingImpulse.X, cm.rollingMask);
                cm.rollingImpulse.Y = blend(zero, warmStartScale * rollingImpulse.Y, cm.rollingMask);
                cm.rollingImpulse.Z = blend(zero, warmStartScale * rollingImpulse.Z, cm.rollingMask);
                cm.frictionImpulse.x = warmStartScale * dot(frictionImpulse, tangent1);
                cm.frictionImpulse.y = warmStartScale * dot(frictionImpulse, tangent2);

                const pointCountW = intsToFloat(&pointCounts);

                var centerA: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };
                var centerB: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };
                var totalFrictionWeight = zero;

                for (0..@intCast(pointCount)) |pointIndex| {
                    const cp = &cm.points[pointIndex];
                    const pointMask = greaterThan(pointCountW, splat(@floatFromInt(pointIndex)));

                    // The C transposes rows of b3ManifoldPoint { anchorA, anchorB, separation, normalImpulse }.
                    var anchorsA: [W]Vec3 = undefined;
                    var anchorsB: [W]Vec3 = undefined;
                    var separations: [W]f32 = undefined;
                    var normalImpulses: [W]f32 = undefined;
                    for (manifoldLanes, 0..) |manifold, lane| {
                        const mp = &manifold.points[pointIndex];
                        anchorsA[lane] = mp.anchorA;
                        anchorsB[lane] = mp.anchorB;
                        separations[lane] = mp.separation;
                        normalImpulses[lane] = mp.normalImpulse;
                    }
                    var rA = gatherVec3(&anchorsA);
                    var rB = gatherVec3(&anchorsB);
                    var separation: FloatW = separations;
                    var normalImpulse: FloatW = normalImpulses;

                    if (anyRecycled) {
                        // Recycled contact: keep anchors but update separation, same as sub-stepping.
                        // Same math and operation order as b3UpdateRecycledManifolds.
                        var baseSeparations: [W]f32 = undefined;
                        for (manifoldLanes, 0..) |manifold, lane| baseSeparations[lane] = manifold.points[pointIndex].baseSeparation;
                        const baseSeparation: FloatW = baseSeparations;

                        const qA = mulFullMV(recycleMatrixA, rA);
                        const qB = mulFullMV(recycleMatrixB, rB);
                        const dp: Vec3W = .{
                            .X = recycleDC.X + (qB.X - qA.X),
                            .Y = recycleDC.Y + (qB.Y - qA.Y),
                            .Z = recycleDC.Z + (qB.Z - qA.Z),
                        };
                        const d = (dp.X * normal.X + dp.Y * normal.Y) + dp.Z * normal.Z;
                        const recycledSeparation = baseSeparation + d;
                        separation = blend(separation, recycledSeparation, recycledMask);

                        // Write back for users and debug draw
                        const recycled: [W]f32 = recycledSeparation;
                        for (0..W) |lane| {
                            if (recycledLanes[lane] != 0 and pointIndex < pointCounts[lane]) {
                                // A recycled lane with points is a real contact manifold, not zero_manifold.
                                const mp = &@constCast(manifoldLanes[lane]).points[pointIndex];
                                mp.separation = recycled[lane];
                                mp.normalVelocity = 0.0;
                                mp.persisted = true;
                            }
                        }
                    }

                    rA.X = blend(zero, rA.X, pointMask);
                    rA.Y = blend(zero, rA.Y, pointMask);
                    rA.Z = blend(zero, rA.Z, pointMask);
                    rB.X = blend(zero, rB.X, pointMask);
                    rB.Y = blend(zero, rB.Y, pointMask);
                    rB.Z = blend(zero, rB.Z, pointMask);
                    separation = blend(zero, separation, pointMask);
                    normalImpulse = blend(zero, normalImpulse, pointMask);

                    // C0 friction center decay. Needed to prevent spinning top drift (GyroscopicPrecession sample).
                    // See details in b3PrepareContacts_Mesh. This code should stay in sync.
                    var weight = min(max(twoW - separation * invTau, minFrictionWeight), oneW);
                    weight = blend(zero, weight, pointMask);
                    centerA = mulAddSV(centerA, weight, rA);
                    centerB = mulAddSV(centerB, weight, rB);
                    totalFrictionWeight = totalFrictionWeight + weight;

                    cp.anchorAs = rA;
                    cp.anchorBs = rB;
                    const liftMask = greaterThan(separation, separationLimit);
                    const lifted = blend(separation, max(separation, separationFloor), liftMask);
                    cp.baseSeparations = lifted - dot(subV(rB, rA), normal);
                    cp.normalImpulses = warmStartScale * normalImpulse;
                    cp.totalNormalImpulses = zero;
                    cp.relativeVelocities = zero;
                    cp.restitutionImpulses = zero;

                    const rnA = cross(rA, normal);
                    const rnB = cross(rB, normal);
                    var kNormal = mA + mB;
                    kNormal = kNormal + dot(rnA, mulMV(iA, rnA));
                    kNormal = kNormal + dot(rnB, mulMV(iB, rnB));
                    const valid = andW(greaterThan(kNormal, zero), pointMask);
                    cp.normalMasses = blend(zero, oneW / kNormal, valid);
                }

                const frictionValid = greaterThan(totalFrictionWeight, zero);
                const invWeight = blend(zero, oneW / totalFrictionWeight, frictionValid);
                centerA = mulSV(invWeight, centerA);
                centerB = mulSV(invWeight, centerB);
                cm.centerA = centerA;
                cm.centerB = centerB;

                for (0..@intCast(pointCount)) |pointIndex| {
                    const cp = &cm.points[pointIndex];
                    const pointMask = greaterThan(pointCountW, splat(@floatFromInt(pointIndex)));
                    const d = subV(cp.anchorAs, centerA);
                    cp.leverArms = blend(zero, @sqrt(dot(d, d)), pointMask);
                }

                {
                    const rtA1 = cross(centerA, tangent1);
                    const rtA2 = cross(centerA, tangent2);
                    const rtB1 = cross(centerB, tangent1);
                    const rtB2 = cross(centerB, tangent2);
                    const iArtA1 = mulMV(iA, rtA1);
                    const iArtA2 = mulMV(iA, rtA2);
                    const iBrtB1 = mulMV(iB, rtB1);
                    const iBrtB2 = mulMV(iB, rtB2);

                    const kxx = ((mA + mB) + dot(rtA1, iArtA1)) + dot(rtB1, iBrtB1);
                    const kyy = ((mA + mB) + dot(rtA2, iArtA2)) + dot(rtB2, iBrtB2);
                    const kxy = dot(rtA1, iArtA2) + dot(rtB1, iBrtB2);

                    const det = kxx * kyy - kxy * kxy;
                    const valid = andW(greaterThan(abs(det), minDet), frictionValid);
                    const invDet = blend(zero, oneW / det, valid);
                    cm.tangentMass.cxx = invDet * kyy;
                    cm.tangentMass.cxy = neg(invDet * kxy);
                    cm.tangentMass.cyy = invDet * kxx;
                }

                {
                    const kTwist = dot(normal, mulMV(invIAB, normal));
                    cm.twistMass = blend(zero, oneW / kTwist, greaterThan(kTwist, zero));
                }
            }

            // Only sample contact point normal velocity if needed.
            const haveRestitution = anyTrue(greaterThan(cw.restitution, zero));
            if (hitEventLanes != 0 or haveRestitution) {
                const bA = gatherBodies(states, &cw.indexA);
                const bB = gatherBodies(states, &cw.indexB);

                for (0..@intCast(manifoldCount)) |manifoldIndex| {
                    const cm = &manifolds[manifoldIndex];

                    for (0..@intCast(cm.pointCount)) |pointIndex| {
                        const cp = &cm.points[pointIndex];

                        const vrA = addV(bA.v, cross(bA.w, cp.anchorAs));
                        const vrB = addV(bB.v, cross(bB.w, cp.anchorBs));
                        const vn = dot(cm.normal, subV(vrB, vrA));
                        cp.relativeVelocities = vn;

                        if (hitEventLanes != 0) {
                            const normalVelocities: [W]f32 = vn;

                            for (0..W) |lane| {
                                if ((hitEventLanes & (@as(u32, 1) << @intCast(lane))) == 0 or manifoldIndex >= manifoldCounts[lane]) {
                                    continue;
                                }

                                const manifold: *c.b3Manifold = cw.contacts[lane].?.manifolds + manifoldIndex;
                                if (pointIndex < manifold.pointCount) {
                                    manifold.points[pointIndex].normalVelocity = normalVelocities[lane];
                                }
                            }
                        }
                    }
                }
            }

            return haveRestitution;
        }

        fn prepareContactsConvex(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            const world: *c.b3World = context.world;
            const spans = &context.widePrepareSpans;
            const wideBase = context.wideConstraints;
            const warmStartScale = if (world.enableWarmStarting) splat(1.0) else zero;
            var anyRestitution = false;

            var wideIndex = block.startIndex;
            const endWideIndex = block.startIndex + block.count;

            // Find color for start index. Linear search but fast.
            var colorIndex: usize = 0;
            while (spans[colorIndex + 1].start <= wideIndex) {
                colorIndex += 1;
            }

            // Loop over block
            while (wideIndex < endWideIndex) {
                const colorWideStart = spans[colorIndex].start;
                const colorWideEndIndex = c.b3MinInt(spans[colorIndex + 1].start, endWideIndex);
                const colorContactCount = spans[colorIndex].count;
                const contactIds = spans[colorIndex].contacts;

                // Loop over color
                while (wideIndex < colorWideEndIndex) : (wideIndex += 1) {
                    const cw: *ContactConstraintWide = getConstraint(wideBase, null, wideIndex, 1);
                    const localWideIndex = wideIndex - colorWideStart;

                    var contacts: [W]?*c.b3Contact = undefined;
                    for (0..W) |lane| {
                        const contactIndex = W * localWideIndex + @as(c_int, @intCast(lane));
                        if (contactIndex < colorContactCount) {
                            const contact = array.get(&world.contacts, contactIds[@intCast(contactIndex)]);
                            base.assert(contact.manifoldCount == 1);
                            contacts[lane] = contact;
                        } else {
                            contacts[lane] = null;
                        }
                    }

                    const haveRestitution = prepareConstraint(cw, &contacts, 1, context, warmStartScale);
                    anyRestitution = anyRestitution or haveRestitution;
                }

                // Advance to next color
                colorIndex += 1;
            }

            if (anyRestitution) {
                @atomicStore(c_int, &context.anyRestitution.value, 1, .seq_cst);
            }
        }

        fn prepareContactsMeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            const world: *c.b3World = context.world;
            const spans = &context.meshPrepareSpans;
            const wideBase = context.wideMeshConstraints;
            const manifoldStarts = context.wideMeshManifoldStarts;
            const warmStartScale = if (world.enableWarmStarting) splat(1.0) else zero;
            var anyRestitution = false;

            var wideIndex = block.startIndex;
            const endWideIndex = block.startIndex + block.count;

            var colorIndex: usize = 0;
            while (spans[colorIndex + 1].start <= wideIndex) {
                colorIndex += 1;
            }

            while (wideIndex < endWideIndex) {
                const colorWideStart = spans[colorIndex].start;
                const colorWideEndIndex = c.b3MinInt(spans[colorIndex + 1].start, endWideIndex);
                const colorContactCount = spans[colorIndex].count;
                const specs = spans[colorIndex].contacts;

                // This order is used to group contacts with similar manifold counts to keep the lanes full.
                const order = spans[colorIndex].order;

                while (wideIndex < colorWideEndIndex) : (wideIndex += 1) {
                    const cw: *ContactConstraintWide = getConstraint(wideBase, manifoldStarts, wideIndex, 0);
                    const localWideIndex = wideIndex - colorWideStart;

                    var contacts: [W]?*c.b3Contact = undefined;
                    for (0..W) |lane| {
                        const contactIndex = W * localWideIndex + @as(c_int, @intCast(lane));
                        if (contactIndex < colorContactCount) {
                            const spec = &specs[@intCast(order[@intCast(contactIndex)])];
                            const contact = array.get(&world.contacts, spec.contactId);
                            base.assert(contact.contactId == spec.contactId);
                            base.assert(contact.manifoldCount == spec.manifoldCount);
                            contacts[lane] = contact;
                        } else {
                            contacts[lane] = null;
                        }
                    }

                    const w: usize = @intCast(wideIndex);
                    const manifoldCount = manifoldStarts[w + 1] - manifoldStarts[w];
                    const haveRestitution = prepareConstraint(cw, &contacts, manifoldCount, context, warmStartScale);
                    anyRestitution = anyRestitution or haveRestitution;
                }

                colorIndex += 1;
            }

            if (anyRestitution) {
                @atomicStore(c_int, &context.anyRestitution.value, 1, .seq_cst);
            }
        }

        fn warmStartContacts(block: c.b3SolverBlock, context: *c.b3StepContext, base_: ?*anyopaque, manifoldStarts: [*c]const c_int, fixedManifoldCount: c_int) void {
            const states = context.states;

            var cursor = getConstraint(base_, manifoldStarts, block.startIndex, fixedManifoldCount);
            for (0..block.count) |_| {
                const cw: *ContactConstraintWide = cursor;
                const manifoldCount = if (fixedManifoldCount > 0) fixedManifoldCount else cw.manifoldCount;
                const anyRolling = allZero(cw.rollingResistance) == false;

                var linearImpulse: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };
                var angularImpulseA: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };
                var angularImpulseB: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };

                const manifolds = manifoldsOf(cw);
                for (manifolds[0..@intCast(manifoldCount)]) |*cm| {
                    var totalNormalImpulse = zero;
                    var momentA: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };
                    var momentB: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };

                    for (cm.points[0..@intCast(cm.pointCount)]) |*cp| {
                        const normalImpulse = cp.normalImpulses;
                        totalNormalImpulse = totalNormalImpulse + normalImpulse;
                        momentA = mulAddSV(momentA, normalImpulse, cp.anchorAs);
                        momentB = mulAddSV(momentB, normalImpulse, cp.anchorBs);
                    }

                    const normal = cm.normal;
                    var frictionImpulse = mulSV(cm.frictionImpulse.x, cm.tangent1);
                    frictionImpulse = mulAddSV(frictionImpulse, cm.frictionImpulse.y, cm.tangent2);

                    const linear = mulAddSV(frictionImpulse, totalNormalImpulse, normal);

                    const twistImpulse = mulSV(cm.twistImpulse, normal);
                    var angularA = addV(addV(cross(momentA, normal), cross(cm.centerA, frictionImpulse)), twistImpulse);
                    var angularB = addV(addV(cross(momentB, normal), cross(cm.centerB, frictionImpulse)), twistImpulse);

                    if (anyRolling) {
                        angularA = addV(angularA, cm.rollingImpulse);
                        angularB = addV(angularB, cm.rollingImpulse);
                    }

                    linearImpulse = addV(linearImpulse, linear);
                    angularImpulseA = addV(angularImpulseA, angularA);
                    angularImpulseB = addV(angularImpulseB, angularB);
                }

                var bA = gatherBodies(states, &cw.indexA);
                var bB = gatherBodies(states, &cw.indexB);

                bA.w = mulSubMV(bA.w, cw.invIA, angularImpulseA);
                bA.v = mulSubSV(bA.v, cw.invMassA, linearImpulse);
                bB.w = mulAddMV(bB.w, cw.invIB, angularImpulseB);
                bB.v = mulAddSV(bB.v, cw.invMassB, linearImpulse);

                scatterBodies(states, &cw.indexA, &bA);
                scatterBodies(states, &cw.indexB, &bB);

                cursor = nextConstraint(cw, manifoldCount);
            }
        }

        // Solve the non-penetration constraints with the soft bias. No friction and no restitution.
        fn pushContacts(block: c.b3SolverBlock, context: *c.b3StepContext, base_: ?*anyopaque, manifoldStarts: [*c]const c_int, fixedManifoldCount: c_int) void {
            const states = context.states;
            const inv_h = splat(context.inv_h);
            const contactSpeed = splat(-context.world.*.contactSpeed);
            const oneW = splat(1.0);

            // Stiffer for static contacts to avoid bodies getting pushed through the ground. Selected per
            // lane from the null body index instead of stored per constraint.
            const dynamicBiasRate = splat(context.contactSoftness.massScale * context.contactSoftness.biasRate);
            const dynamicMassScale = splat(context.contactSoftness.massScale);
            const dynamicImpulseScale = splat(context.contactSoftness.impulseScale);
            const staticBiasRate = splat(context.staticSoftness.massScale * context.staticSoftness.biasRate);
            const staticMassScale = splat(context.staticSoftness.massScale);
            const staticImpulseScale = splat(context.staticSoftness.impulseScale);

            var cursor = getConstraint(base_, manifoldStarts, block.startIndex, fixedManifoldCount);
            for (0..block.count) |_| {
                const cw: *ContactConstraintWide = cursor;
                const manifoldCount = if (fixedManifoldCount > 0) fixedManifoldCount else cw.manifoldCount;
                var bA = gatherBodies(states, &cw.indexA);
                var bB = gatherBodies(states, &cw.indexB);

                const soft = softMask(&cw.indexA, &cw.indexB);
                const biasRate = blend(dynamicBiasRate, staticBiasRate, soft);
                const massScale = blend(dynamicMassScale, staticMassScale, soft);
                const impulseScale = blend(dynamicImpulseScale, staticImpulseScale, soft);

                const dp = subV(bB.dp, bA.dp);
                const invMass = cw.invMassA + cw.invMassB;

                const manifolds = manifoldsOf(cw);
                for (manifolds[0..@intCast(manifoldCount)]) |*cm| {
                    // Convert to normals to local space to reduce transform math.
                    const normalSeparation = dot(cm.normal, dp);
                    const normalA = invRotateVector(bA.dq, cm.normal);
                    const normalB = invRotateVector(bB.dq, cm.normal);

                    var linearNormalVelocity = dot(cm.normal, subV(bB.v, bA.v));
                    var manifoldImpulse = zero;

                    for (cm.points[0..@intCast(cm.pointCount)]) |*cp| {
                        // Fixed anchor points for applying impulses
                        const rA = cp.anchorAs;
                        const rB = cp.anchorBs;

                        const s = (normalSeparation + (dot(normalB, rB) - dot(normalA, rA))) + cp.baseSeparations;

                        // Apply speculative bias if separation is greater than zero, otherwise apply soft constraint bias
                        const separated = greaterThan(s, zero);

                        // Speculative bias - positive
                        const specBias = s * inv_h;

                        // Overlap bias - negative
                        const overlapBias = max(biasRate * s, contactSpeed);
                        const velocityBias = blend(overlapBias, specBias, separated);

                        const pointMassScale = blend(massScale, oneW, separated);
                        const pointImpulseScale = blend(impulseScale, zero, separated);

                        const uA = cross(rA, cm.normal);
                        const uB = cross(rB, cm.normal);
                        const gA = mulMV(cw.invIA, uA);
                        const gB = mulMV(cw.invIB, uB);

                        const vn = linearNormalVelocity + (dot(uB, bB.w) - dot(uA, bA.w));

                        const negImpulse = cp.normalMasses * (pointMassScale * vn + velocityBias) + pointImpulseScale * cp.normalImpulses;
                        const impulse = max(neg(negImpulse), neg(cp.normalImpulses));
                        cp.normalImpulses = cp.normalImpulses + impulse;

                        linearNormalVelocity = mulAdd(linearNormalVelocity, invMass, impulse);
                        manifoldImpulse = manifoldImpulse + impulse;
                        bA.w = mulSubSV(bA.w, impulse, gA);
                        bB.w = mulAddSV(bB.w, impulse, gB);
                    }

                    const P = mulSV(manifoldImpulse, cm.normal);
                    bA.v = mulSubSV(bA.v, cw.invMassA, P);
                    bB.v = mulAddSV(bB.v, cw.invMassB, P);
                }

                scatterBodies(states, &cw.indexA, &bA);
                scatterBodies(states, &cw.indexB, &bB);

                cursor = nextConstraint(cw, manifoldCount);
            }
        }

        // Solve the normal constraint, friction, and rolling resistance.
        fn solveContacts(block: c.b3SolverBlock, context: *c.b3StepContext, base_: ?*anyopaque, manifoldStarts: [*c]const c_int, fixedManifoldCount: c_int) void {
            const states = context.states;
            const inv_h = splat(context.inv_h);
            const oneW = splat(1.0);
            const epsilonW = splat(flt_epsilon);

            var cursor = getConstraint(base_, manifoldStarts, block.startIndex, fixedManifoldCount);
            for (0..block.count) |_| {
                const cw: *ContactConstraintWide = cursor;
                const manifoldCount = if (fixedManifoldCount > 0) fixedManifoldCount else cw.manifoldCount;
                var bA = gatherBodies(states, &cw.indexA);
                var bB = gatherBodies(states, &cw.indexB);

                const anyRolling = allZero(cw.rollingResistance) == false;
                const dp = subV(bB.dp, bA.dp);
                const invMass = cw.invMassA + cw.invMassB;

                const manifolds = manifoldsOf(cw);
                for (manifolds[0..@intCast(manifoldCount)]) |*cm| {
                    const normalSeparation = dot(cm.normal, dp);
                    const normalA = invRotateVector(bA.dq, cm.normal);
                    const normalB = invRotateVector(bB.dq, cm.normal);

                    const dv = subV(bB.v, bA.v);
                    var linearNormalVelocity = dot(cm.normal, dv);
                    const linearTangentVelocity1 = dot(cm.tangent1, dv) - cm.tangentVelocity1;
                    const linearTangentVelocity2 = dot(cm.tangent2, dv) - cm.tangentVelocity2;
                    var manifoldImpulse = zero;

                    var totalNormalImpulse = zero;
                    var totalTwistLimit = zero;

                    // Normal contraints
                    for (cm.points[0..@intCast(cm.pointCount)]) |*cp| {
                        // Fixed anchor points for applying impulses
                        const rA = cp.anchorAs;
                        const rB = cp.anchorBs;

                        const s = (normalSeparation + (dot(normalB, rB) - dot(normalA, rA))) + cp.baseSeparations;

                        // Speculative bias, positive if separated and zero if overlapped
                        const velocityBias = max(zero, s * inv_h);

                        const uA = cross(rA, cm.normal);
                        const uB = cross(rB, cm.normal);
                        const gA = mulMV(cw.invIA, uA);
                        const gB = mulMV(cw.invIB, uB);

                        const vn = linearNormalVelocity + (dot(uB, bB.w) - dot(uA, bA.w));

                        const negImpulse = cp.normalMasses * (vn + velocityBias);
                        const impulse = max(neg(negImpulse), neg(cp.normalImpulses));
                        const newImpulse = cp.normalImpulses + impulse;
                        cp.normalImpulses = newImpulse;
                        cp.totalNormalImpulses = cp.totalNormalImpulses + newImpulse;
                        totalNormalImpulse = totalNormalImpulse + newImpulse;
                        totalTwistLimit = totalTwistLimit + cp.leverArms * newImpulse;

                        linearNormalVelocity = mulAdd(linearNormalVelocity, invMass, impulse);
                        manifoldImpulse = manifoldImpulse + impulse;
                        bA.w = mulSubSV(bA.w, impulse, gA);
                        bB.w = mulAddSV(bB.w, impulse, gB);
                    }

                    // Rolling resistance. After normal constraints because it uses the normal impulse.
                    if (anyRolling) {
                        // flip A/B order to negate
                        var deltaImpulse = mulMV(cw.rollingMass, subV(bA.w, bB.w));
                        const oldImpulse = cm.rollingImpulse;
                        cm.rollingImpulse = addV(oldImpulse, deltaImpulse);

                        const maxImpulse = cw.rollingResistance * totalNormalImpulse;
                        const lengthSquared = dot(cm.rollingImpulse, cm.rollingImpulse);

                        const mask = greaterThan(lengthSquared, mulAdd(epsilonW, maxImpulse, maxImpulse));

                        // No approximate _mm_rsqrt_ps here to maintain cross-platform determinism
                        const normalize = maxImpulse / (@sqrt(lengthSquared) + epsilonW);
                        const scale = blend(oneW, normalize, mask);

                        // Blend the result to ensure there are no +/-0 determinism problems, since 0 * -1 == -0.
                        const scaledImpulse = mulSV(scale, cm.rollingImpulse);
                        cm.rollingImpulse.X = blend(zero, scaledImpulse.X, cm.rollingMask);
                        cm.rollingImpulse.Y = blend(zero, scaledImpulse.Y, cm.rollingMask);
                        cm.rollingImpulse.Z = blend(zero, scaledImpulse.Z, cm.rollingMask);

                        deltaImpulse = subV(cm.rollingImpulse, oldImpulse);

                        bA.w = mulSubMV(bA.w, cw.invIA, deltaImpulse);
                        bB.w = mulAddMV(bB.w, cw.invIB, deltaImpulse);
                    }

                    // Central twist friction. Friction goes last to improve stacking stability.
                    {
                        const twistSpeed = dot(cm.normal, subV(bB.w, bA.w));
                        const maxLambda = cw.friction * totalTwistLimit;
                        const oldImpulse = cm.twistImpulse;
                        var impulse = neg(cm.twistMass * twistSpeed);
                        impulse = max(neg(maxLambda) - oldImpulse, min(impulse, maxLambda - oldImpulse));
                        cm.twistImpulse = oldImpulse + impulse;

                        bA.w = mulSubSV(bA.w, impulse, mulMV(cw.invIA, cm.normal));
                        bB.w = mulAddSV(bB.w, impulse, mulMV(cw.invIB, cm.normal));
                    }

                    // Central friction. Friction goes last to improve stacking stability.
                    {
                        const tangent1 = cm.tangent1;
                        const tangent2 = cm.tangent2;

                        // Fixed anchor points for applying impulses
                        const rA = cm.centerA;
                        const rB = cm.centerB;

                        const angularRelativeVelocity = subV(cross(bB.w, rB), cross(bA.w, rA));

                        // Relative tangent velocity at contact
                        const vt: Vec2W = .{
                            .x = linearTangentVelocity1 + dot(angularRelativeVelocity, tangent1),
                            .y = linearTangentVelocity2 + dot(angularRelativeVelocity, tangent2),
                        };

                        // Incremental tangent impulse
                        var deltaImpulse = mulMV2(cm.tangentMass, vt);
                        deltaImpulse = .{ .x = neg(deltaImpulse.x), .y = neg(deltaImpulse.y) };
                        var newImpulse: Vec2W = .{ .x = cm.frictionImpulse.x + deltaImpulse.x, .y = cm.frictionImpulse.y + deltaImpulse.y };

                        const maxImpulse = cw.friction * totalNormalImpulse;

                        // Clamp the accumulated impulse
                        const lengthSquared = newImpulse.x * newImpulse.x + newImpulse.y * newImpulse.y;

                        // Max impulse can be zero
                        const mask = greaterThan(lengthSquared, maxImpulse * maxImpulse);

                        // No approximate _mm_rsqrt_ps here to maintain cross-platform determinism. Add epsilon to avoid divide by
                        // zero.
                        const normalize = maxImpulse / (@sqrt(lengthSquared) + epsilonW);
                        const scale = blend(oneW, normalize, mask);
                        newImpulse = .{ .x = scale * newImpulse.x, .y = scale * newImpulse.y };

                        deltaImpulse = .{ .x = newImpulse.x - cm.frictionImpulse.x, .y = newImpulse.y - cm.frictionImpulse.y };

                        cm.frictionImpulse = newImpulse;

                        // Apply delta impulse
                        var P = addV(mulSV(deltaImpulse.x, tangent1), mulSV(deltaImpulse.y, tangent2));
                        bA.w = mulSubMV(bA.w, cw.invIA, cross(rA, P));
                        bB.w = mulAddMV(bB.w, cw.invIB, cross(rB, P));

                        P = mulAddSV(P, manifoldImpulse, cm.normal);
                        bA.v = mulSubSV(bA.v, cw.invMassA, P);
                        bB.v = mulAddSV(bB.v, cw.invMassB, P);
                    }
                }

                scatterBodies(states, &cw.indexA, &bA);
                scatterBodies(states, &cw.indexB, &bB);

                cursor = nextConstraint(cw, manifoldCount);
            }
        }

        fn applyRestitution(block: c.b3SolverBlock, context: *c.b3StepContext, base_: ?*anyopaque, manifoldStarts: [*c]const c_int, fixedManifoldCount: c_int) void {
            const states = context.states;
            const inv_h = splat(context.inv_h);
            const negRestitutionThreshold = splat(-context.world.*.restitutionThreshold);
            const propagate = context.world.*.enableRestitutionPropagation;

            var next = getConstraint(base_, manifoldStarts, block.startIndex, fixedManifoldCount);
            for (0..block.count) |_| {
                const cw: *ContactConstraintWide = next;
                const manifoldCount = if (fixedManifoldCount > 0) fixedManifoldCount else cw.manifoldCount;
                next = nextConstraint(cw, manifoldCount);

                if (propagate == false and allZero(cw.restitution)) {
                    continue;
                }

                var bA = gatherBodies(states, &cw.indexA);
                var bB = gatherBodies(states, &cw.indexB);

                const restitutionMask = greaterThan(cw.restitution, zero);
                const dp = subV(bB.dp, bA.dp);

                const manifolds = manifoldsOf(cw);
                for (manifolds[0..@intCast(manifoldCount)]) |*cm| {
                    const normalSeparation = dot(cm.normal, dp);
                    const normalA = invRotateVector(bA.dq, cm.normal);
                    const normalB = invRotateVector(bB.dq, cm.normal);

                    for (cm.points[0..@intCast(cm.pointCount)]) |*cp| {
                        const rA = cp.anchorAs;
                        const rB = cp.anchorBs;

                        const s = (normalSeparation + (dot(normalB, rB) - dot(normalA, rA))) + cp.baseSeparations;

                        const normalMass = if (propagate) cp.normalMasses else blend(zero, cp.normalMasses, restitutionMask);

                        const compressionImpulse = cp.totalNormalImpulses - cp.restitutionImpulses;
                        const armed = andW(andW(restitutionMask, lessThan(cp.relativeVelocities, negRestitutionThreshold)), greaterThan(compressionImpulse, zero));

                        const specBias = max(zero, s * inv_h);
                        const velocityBias = blend(specBias, cw.restitution * cp.relativeVelocities, armed);

                        const vrA = addV(bA.v, cross(bA.w, rA));
                        const vrB = addV(bB.v, cross(bB.w, rB));
                        const vn = dot(subV(vrB, vrA), cm.normal);

                        const negImpulse = normalMass * (vn + velocityBias);

                        const newImpulse = max(cp.normalImpulses - negImpulse, zero);
                        var impulse = newImpulse - cp.normalImpulses;

                        const approachImpulse = min(max(neg(normalMass * vn), zero), max(impulse, zero));
                        const allowance = cw.restitution * (compressionImpulse + approachImpulse) - cp.restitutionImpulses;
                        const maxImpulse = approachImpulse + max(allowance, zero);
                        impulse = blend(impulse, min(impulse, maxImpulse), armed);

                        cp.normalImpulses = cp.normalImpulses + impulse;
                        cp.restitutionImpulses = cp.restitutionImpulses + (impulse - approachImpulse);
                        cp.totalNormalImpulses = cp.totalNormalImpulses + impulse;

                        const P = mulSV(impulse, cm.normal);
                        bA.w = mulSubMV(bA.w, cw.invIA, cross(rA, P));
                        bA.v = mulSubSV(bA.v, cw.invMassA, P);
                        bB.w = mulAddMV(bB.w, cw.invIB, cross(rB, P));
                        bB.v = mulAddSV(bB.v, cw.invMassB, P);
                    }
                }

                scatterBodies(states, &cw.indexA, &bA);
                scatterBodies(states, &cw.indexB, &bB);
            }
        }

        // Store impulses by contact constraint
        fn storeImpulses(block: c.b3SolverBlock, context: *c.b3StepContext, workerIndex: c_int, base_: ?*anyopaque, manifoldStarts: [*c]const c_int, fixedManifoldCount: c_int) void {
            const world: *c.b3World = context.world;
            const taskContext: *c.b3TaskContext = world.taskContexts.data + @as(usize, @intCast(workerIndex));
            const hitEventBitSet = &taskContext.hitEventBitSet;
            var hasHitEvents = taskContext.hasHitEvents;
            const negHitThreshold = -world.hitEventThreshold;

            var cursor = getConstraint(base_, manifoldStarts, block.startIndex, fixedManifoldCount);
            for (0..block.count) |i| {
                const cw: *ContactConstraintWide = cursor;
                const manifoldCount = if (fixedManifoldCount > 0) fixedManifoldCount else cw.manifoldCount;
                const manifolds = manifoldsOf(cw);

                // Prefetch the next wide constraint's convex manifolds and the contacts two ahead.
                // The manifold address comes from the contact, which was prefetched in the previous iteration.
                if (fixedManifoldCount == 1 and i + 1 < block.count) {
                    const next: *ContactConstraintWide = getConstraint(base_, manifoldStarts, block.startIndex + @as(c_int, @intCast(i + 1)), fixedManifoldCount);
                    for (next.contacts) |maybe_contact| {
                        if (maybe_contact) |nextContact| prefetchRange(nextContact.manifolds, @sizeOf(c.b3Manifold));
                    }
                }

                if (i + 2 < block.count) {
                    const next2: *ContactConstraintWide = getConstraint(base_, manifoldStarts, block.startIndex + @as(c_int, @intCast(i + 2)), fixedManifoldCount);
                    for (next2.contacts) |maybe_contact| {
                        // Fields used here: contactId, flags, manifolds, manifoldCount
                        if (maybe_contact) |contact| prefetchRange(contact, @offsetOf(c.b3Contact, "cachedRotationA"));
                    }
                }

                // Pay the cache misses up front.
                var laneManifolds: [W][*c]c.b3Manifold = undefined;
                for (cw.contacts, 0..) |maybe_contact, lane| {
                    laneManifolds[lane] = if (maybe_contact) |contact| contact.manifolds else null;
                }

                for (cw.contacts, 0..) |maybe_contact, lane| {
                    const contact = maybe_contact orelse continue;

                    const laneManifoldCount = if (fixedManifoldCount > 0) fixedManifoldCount else contact.manifoldCount;
                    base.assert(laneManifoldCount == contact.manifoldCount and laneManifoldCount <= manifoldCount);

                    for (manifolds[0..@intCast(laneManifoldCount)], 0..) |*cm, manifoldIndex| {
                        const m: *c.b3Manifold = laneManifolds[lane] + manifoldIndex;

                        const f1 = laneOf(cm.frictionImpulse.x, lane);
                        const f2 = laneOf(cm.frictionImpulse.y, lane);
                        m.frictionImpulse = .{
                            .x = f1 * laneOf(cm.tangent1.X, lane) + f2 * laneOf(cm.tangent2.X, lane),
                            .y = f1 * laneOf(cm.tangent1.Y, lane) + f2 * laneOf(cm.tangent2.Y, lane),
                            .z = f1 * laneOf(cm.tangent1.Z, lane) + f2 * laneOf(cm.tangent2.Z, lane),
                        };
                        m.twistImpulse = laneOf(cm.twistImpulse, lane);
                        m.rollingImpulse = .{
                            .x = laneOf(cm.rollingImpulse.X, lane),
                            .y = laneOf(cm.rollingImpulse.Y, lane),
                            .z = laneOf(cm.rollingImpulse.Z, lane),
                        };

                        const pointCount = m.pointCount;
                        base.assert(pointCount <= cm.pointCount);
                        for (cm.points[0..@intCast(pointCount)], m.points[0..@intCast(pointCount)]) |*cp, *mp| {
                            mp.normalImpulse = laneOf(cp.normalImpulses, lane);
                            mp.totalNormalImpulse = laneOf(cp.totalNormalImpulses, lane);
                        }
                    }

                    if ((contact.flags & sim_enable_hit_event) != 0) {
                        var flagged = false;
                        var manifoldIndex: usize = 0;
                        while (manifoldIndex < laneManifoldCount and flagged == false) : (manifoldIndex += 1) {
                            const m: *const c.b3Manifold = contact.manifolds + manifoldIndex;
                            for (m.points[0..@intCast(m.pointCount)]) |*mp| {
                                // Need to check total impulse because the point may be speculative and not colliding
                                if (mp.normalVelocity < negHitThreshold and mp.totalNormalImpulse > 0.0) {
                                    c.b3SetBit(hitEventBitSet, @intCast(contact.contactId));
                                    hasHitEvents = true;
                                    flagged = true;
                                    break;
                                }
                            }
                        }
                    }
                }

                cursor = nextConstraint(cw, manifoldCount);
            }

            taskContext.hasHitEvents = hasHitEvents;
        }

        // These wrappers allow the implementation be shared between convex and mesh contacts.

        fn colorOf(block: c.b3SolverBlock, context: *c.b3StepContext) *c.b3GraphColor {
            return &context.graph.*.colors[block.colorIndex];
        }

        fn warmStartContactsConvex(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            warmStartContacts(block, context, colorOf(block, context).wideConstraints, null, 1);
        }

        fn pushContactsConvex(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            pushContacts(block, context, colorOf(block, context).wideConstraints, null, 1);
        }

        fn solveContactsConvex(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            solveContacts(block, context, colorOf(block, context).wideConstraints, null, 1);
        }

        fn applyRestitutionConvex(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            applyRestitution(block, context, colorOf(block, context).wideConstraints, null, 1);
        }

        fn storeImpulsesConvex(block: c.b3SolverBlock, context: *c.b3StepContext, workerIndex: c_int) callconv(.c) void {
            storeImpulses(block, context, workerIndex, context.wideConstraints, null, 1);
        }

        fn warmStartContactsMeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            const color = colorOf(block, context);
            warmStartContacts(block, context, color.wideMeshConstraints, color.wideMeshManifoldStarts, 0);
        }

        fn pushContactsMeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            const color = colorOf(block, context);
            pushContacts(block, context, color.wideMeshConstraints, color.wideMeshManifoldStarts, 0);
        }

        fn solveContactsMeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            const color = colorOf(block, context);
            solveContacts(block, context, color.wideMeshConstraints, color.wideMeshManifoldStarts, 0);
        }

        fn applyRestitutionMeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) callconv(.c) void {
            const color = colorOf(block, context);
            applyRestitution(block, context, color.wideMeshConstraints, color.wideMeshManifoldStarts, 0);
        }

        fn storeImpulsesMeshWide(block: c.b3SolverBlock, context: *c.b3StepContext, workerIndex: c_int) callconv(.c) void {
            storeImpulses(block, context, workerIndex, context.wideMeshConstraints, context.wideMeshManifoldStarts, 0);
        }

        // ---------------------------------------------------------------------------------
        // convex_manifold_wide.inl

        comptime {
            if (W > c.B3_HULL_SOA_PADDING) @compileError("hull SoA padding must cover the SIMD width");
            if (c.B3_MAX_HULL_VERTICES != 128) @compileError("B3_HULL_BIT_COUNT assumes 128 vertices");
        }

        fn roundUpToWidth(count: c_int) c_int {
            return (count + W - 1) & ~@as(c_int, W - 1);
        }

        /// Transform a SoA point/normal stream (already split into X/Y/Z) by out = -(R*v (+t)).
        /// The inputs come straight from the hull's stored SoA arrays, so there's no transpose here.
        fn negativeTransformFromSoA(R: c.b3Matrix3, p: Vec3, inX: [*]const f32, inY: [*]const f32, inZ: [*]const f32, n: c_int, outX: [*]f32, outY: [*]f32, outZ: [*]f32, isPoint: bool) void {
            // row-column
            const r0: Vec3W = .{ .X = splat(R.cx.x), .Y = splat(R.cy.x), .Z = splat(R.cz.x) };
            const r1: Vec3W = .{ .X = splat(R.cx.y), .Y = splat(R.cy.y), .Z = splat(R.cz.y) };
            const r2: Vec3W = .{ .X = splat(R.cx.z), .Y = splat(R.cy.z), .Z = splat(R.cz.z) };

            var t: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };
            if (isPoint) {
                t = splatV(p);
            }

            var i: usize = 0;
            while (i < n) : (i += W) {
                const v = loadV(inX + i, inY + i, inZ + i);

                // Rotate one vector per lane
                var out: Vec3W = .{ .X = dot(r0, v), .Y = dot(r1, v), .Z = dot(r2, v) };

                if (isPoint) {
                    out = addV(out, t);
                }

                storeV(outX + i, outY + i, outZ + i, negV(out));
            }
        }

        const hull_bit_count = 7;

        const Support = struct { support: f32, vertexIndex: c_int };

        /// SIMD support point calculation using a SoA vertex array padded with repeats of the first vertex
        /// to a multiple of 8.
        ///
        /// This minimizes (bias - dot), where the caller is expected to provide a bias that makes this always positive.
        /// It can be direction dependent. The bias should be just big enough to ensure the value is positive because
        /// an excessive bias causes a precision loss in the support calculation.
        ///
        /// The vertex index is embedded in the low hull_bit_count mantissa bits of the value. By minimizing a value that
        /// is always positive, the minimum carries the smallest index so that padded SoA values will never win. This is the
        /// purpose of using the bias instead of maximizing the dot directly.
        ///
        /// The support is then recomputed exactly as dot(normal, vertex), without the embedded index.
        fn getSupportWide(normal: Vec3, vx: [*]const f32, vy: [*]const f32, vz: [*]const f32, n: c_int, bias: f32) Support {
            const normalW = splatV(normal);
            const biasV = splat(bias);

            // Start the minimum at a large value.
            var minValue = splat(inf);

            // Tail lanes hold vertex 0 with index bits >= vertexCount, so they never become the min value.
            var i: c_int = 0;
            while (i < n) : (i += W) {
                const offset: usize = @intCast(i);
                const v = loadV(vx + offset, vy + offset, vz + offset);
                const d = dot(normalW, v);

                // This is always positive.
                const value = biasV - d;
                const augmentedValue = embedIndex(value, i, hull_bit_count);
                minValue = min(minValue, augmentedValue);
            }

            // One horizontal min, the winning lane's value and index bits ride through.
            const vi = minIndex(minValue, hull_bit_count);
            const k: usize = @intCast(vi);

            // Exact support for the chosen vertex.
            return .{ .support = normal.x * vx[k] + normal.y * vy[k] + normal.z * vz[k], .vertexIndex = vi };
        }

        fn getFaceSeparation(direction: Vec3, planeSeparation: f32, vx: [*]const f32, vy: [*]const f32, vz: [*]const f32, n: c_int, center: Vec3, extents: Vec3, vertexIndex: *c_int) f32 {
            const bias = c.b3Dot(direction, center) + 1.0625 * c.b3Dot(c.b3Abs(direction), extents);
            const result = getSupportWide(direction, vx, vy, vz, n, bias);
            vertexIndex.* = result.vertexIndex;
            return planeSeparation - result.support;
        }

        /// Wide dot(n, d) for all face normals n of the hull, padded to the SIMD width.
        fn getFaceDots(hull: *const HullData, d: Vec3, dots: [*]f32) void {
            const faceStride: usize = @intCast(c.b3GetHullSoaStride(hull.faceCount));
            const nx: [*]const f32 = c.b3GetHullSoaNormals(hull);
            const ny = nx + faceStride;
            const nz = ny + faceStride;

            const dW = splatV(d);

            const wideFaceCount: usize = @intCast(roundUpToWidth(hull.faceCount));
            var i: usize = 0;
            while (i < wideFaceCount) : (i += W) {
                // dot product per lane
                const m = dot(loadV(nx + i, ny + i, nz + i), dW);
                store(dots + i, m);
            }
        }

        // dot(n, otherCenter) - offset for all faces of the hull, padded to the SIMD width.
        fn getFacePlaneSeparations(hull: *const HullData, otherCenter: Vec3, separations: [*]f32) void {
            getFaceDots(hull, otherCenter, separations);

            const planes = c.b3GetHullPlanes(hull);
            for (0..@intCast(hull.faceCount)) |i| {
                separations[i] -= planes[i].offset;
            }
        }

        // Re-test edge candidates against the plane separations of a probe point on the other hull
        fn filterEdgeCandidates(hull: *const HullData, planeSeparations: [*]const f32, bound: f32, edgeIndices: [*]c_int, count: c_int) c_int {
            const halfEdges = c.b3GetHullEdges(hull);
            const cosines = c.b3GetHullEdgeCosines(hull);
            var keptCount: c_int = 0;

            for (0..@intCast(count)) |k| {
                const i: usize = @intCast(edgeIndices[k]);
                const face1 = halfEdges[i].face;
                const face2 = halfEdges[i + 1].face;
                const cosine = cosines[i >> 1];
                edgeIndices[@intCast(keptCount)] = @intCast(i);
                keptCount += testEdgeCandidateSorted(planeSeparations[face1], planeSeparations[face2], cosine, bound);
            }

            return keptCount;
        }

        // Temporary abbreviations for convenience.
        const NE = c.B3_MAX_HULL_EDGES + W;
        const NF = c.B3_MAX_HULL_FACES + W;
        const NV = c.B3_MAX_HULL_VERTICES + W;

        fn faceAxis(feature: c.b3SeparatingFeature) c.b3SeparatingAxis {
            return .{ .normal = c.b3Vec3_zero, .separation = -inf, .indexA = c.B3_NULL_INDEX, .indexB = c.B3_NULL_INDEX, .type = feature };
        }

        // SIMD separating axis test based on an implementation developed by Cairn Overturf.
        // See his article: https://cairnc.github.io/posts/improvements-to-the-separating-axis/
        fn computeSeparatingAxis(hullA: *const HullData, hullB: *const HullData, xfB: c.b3Transform, earlyReturn: bool) callconv(.c) c.b3AxisQuery {
            const R = c.b3MakeMatrixFromQuat(xfB.q);
            const invR = c.b3Transpose(R);

            const speculativeDistance = cs.speculativeDistance();

            var res: c.b3AxisQuery = .{
                .faceA = faceAxis(c.b3_faceAxisA),
                .faceB = faceAxis(c.b3_faceAxisB),
                .edge = faceAxis(c.b3_edgePairAxis),
                .separatedFeature = c.b3_invalidAxis,
            };

            const faceCountA = hullA.faceCount;
            const planesA = c.b3GetHullPlanes(hullA);

            const vertexStrideB: usize = @intCast(c.b3GetHullSoaStride(hullB.vertexCount));
            const vxB: [*]const f32 = c.b3GetHullSoaVertices(hullB);
            const vyB = vxB + vertexStrideB;
            const vzB = vyB + vertexStrideB;
            const wideVertexCountB = roundUpToWidth(hullB.vertexCount);

            const cB = c.b3AABB_Center(hullB.aabb);
            const hB = c.b3AABB_Extents(hullB.aabb);

            // The hulls have a precomputed inner radius and centroid.
            // A given axis cannot achieve a separation larger than:
            // dot(axis, centerB - centerA) - innerRadiusA - innerRadiusB
            // So this is the upper bound for the separation of a candidate axis.
            // An axis can be skipped if it has an upper bound that is less than the current
            // best separation. This lets me skip many of the candidates without computing
            // support points.

            const deltaCenter = c.b3Sub(c.b3Add(c.b3MulMV(R, hullB.center), xfB.p), hullA.center);
            const centerDistance = c.b3Length(deltaCenter);
            const radius = hullA.innerRadius + hullB.innerRadius;

            // Adjust the radius to ensure the best axis isn't skipped.
            const radiusBound = radius - (cs.linearSlop() + 0.001 * (centerDistance + radius));

            // Compute dot(normalA, centerDelta) for all face normals of hullA.
            var dotA: [NF]f32 align(alignment) = undefined;
            getFaceDots(hullA, deltaCenter, &dotA);

            // Find the face of hullA that most aligns with centerDelta.
            var seedIndexA: c_int = 0;
            var maxDotA = dotA[0];
            for (1..@intCast(faceCountA)) |i| {
                if (dotA[i] > maxDotA) {
                    maxDotA = dotA[i];
                    seedIndexA = @intCast(i);
                }
            }

            // Use the seed to get a lower bound on the separation for the faces of hullA.
            var floorA = -inf;
            var seedSeparationA = -inf;
            var seedVertexB: c_int = 0;
            if (earlyReturn) {
                const plane = planesA[@intCast(seedIndexA)];
                const direction = c.b3Neg(c.b3MulMV(invR, plane.normal));
                const planeSeparation = c.b3Dot(plane.normal, xfB.p) - plane.offset;
                seedSeparationA = getFaceSeparation(direction, planeSeparation, vxB, vyB, vzB, wideVertexCountB, cB, hB, &seedVertexB);
                floorA = c.b3MinFloat(seedSeparationA, speculativeDistance);
            }

            // Test A's face planes against B's vertices.
            for (0..@intCast(faceCountA)) |i| {
                // The bound offset ensures the seed will be evaluated.
                if (dotA[i] - radiusBound < c.b3MaxFloat(floorA, res.faceA.separation)) {
                    continue;
                }

                const plane = planesA[i];
                var vertexIndex = seedVertexB;
                var separation = seedSeparationA;

                // Avoid recomputing the seed face separation.
                if (earlyReturn == false or i != seedIndexA) {
                    const direction = c.b3Neg(c.b3MulMV(invR, plane.normal));
                    const planeSeparation = c.b3Dot(plane.normal, xfB.p) - plane.offset;
                    separation = getFaceSeparation(direction, planeSeparation, vxB, vyB, vzB, wideVertexCountB, cB, hB, &vertexIndex);
                }

                if (separation > res.faceA.separation) {
                    res.faceA.normal = plane.normal;
                    res.faceA.separation = separation;
                    res.faceA.indexA = @intCast(i);
                    res.faceA.indexB = vertexIndex;
                    if (separation > speculativeDistance and earlyReturn) {
                        res.separatedFeature = c.b3_faceAxisA;
                        return res;
                    }
                }
            }

            // B3_VALIDATE( res.faceA.indexA != B3_NULL_INDEX );

            const faceCountB = hullB.faceCount;
            const planesB = c.b3GetHullPlanes(hullB);

            const vertexStrideA: usize = @intCast(c.b3GetHullSoaStride(hullA.vertexCount));
            const vxA: [*]const f32 = c.b3GetHullSoaVertices(hullA);
            const vyA = vxA + vertexStrideA;
            const vzA = vyA + vertexStrideA;
            const wideVertexCountA = roundUpToWidth(hullA.vertexCount);

            const cA = c.b3AABB_Center(hullA.aabb);
            const hA = c.b3AABB_Extents(hullA.aabb);

            // Similarly, find the face of hullB that most aligns with the vector pointing from centerB to centerA.
            var dotB: [NF]f32 align(alignment) = undefined;
            getFaceDots(hullB, c.b3Neg(c.b3MulMV(invR, deltaCenter)), &dotB);

            var seedIndexB: c_int = 0;
            var maxDotB = dotB[0];
            for (1..@intCast(faceCountB)) |i| {
                if (dotB[i] > maxDotB) {
                    maxDotB = dotB[i];
                    seedIndexB = @intCast(i);
                }
            }

            // Get a lower bound on the separation for the faces of hullB.
            var floorB = -inf;
            var seedSeparationB = -inf;
            var seedVertexA: c_int = 0;
            if (earlyReturn) {
                const plane = planesB[@intCast(seedIndexB)];
                const direction = c.b3Neg(c.b3MulMV(R, plane.normal));
                const planeSeparation = c.b3Dot(direction, xfB.p) - plane.offset;
                seedSeparationB = getFaceSeparation(direction, planeSeparation, vxA, vyA, vzA, wideVertexCountA, cA, hA, &seedVertexA);

                // Include the floor set by hull A faces.
                floorB = c.b3MaxFloat(seedSeparationB, res.faceA.separation);
                floorB = c.b3MinFloat(floorB, speculativeDistance);
            }

            // Test B's face planes against A's vertices.
            for (0..@intCast(faceCountB)) |i| {
                if (dotB[i] - radiusBound < c.b3MaxFloat(floorB, res.faceB.separation)) {
                    continue;
                }

                const plane = planesB[i];
                const direction = c.b3Neg(c.b3MulMV(R, plane.normal));
                var vertexIndex = seedVertexA;
                var separation = seedSeparationB;

                // Avoid recomputing the seed face separation.
                if (earlyReturn == false or i != seedIndexB) {
                    const planeSeparation = c.b3Dot(direction, xfB.p) - plane.offset;
                    separation = getFaceSeparation(direction, planeSeparation, vxA, vyA, vzA, wideVertexCountA, cA, hA, &vertexIndex);
                }

                if (separation > res.faceB.separation) {
                    res.faceB.normal = direction;
                    res.faceB.separation = separation;
                    res.faceB.indexA = vertexIndex;
                    res.faceB.indexB = @intCast(i);
                    if (separation > speculativeDistance and earlyReturn) {
                        res.separatedFeature = c.b3_faceAxisB;
                        return res;
                    }
                }
            }

            // Transform B into A's space once, into SoA arrays. Extra space so tail can be set to zero.
            comptime {
                if ((c.B3_MAX_HULL_EDGES & (W - 1)) != 0) @compileError("must be multiple of SIMD width");
                if ((c.B3_MAX_HULL_FACES & (c.B3_HULL_SOA_PADDING - 1)) != 0) @compileError("must be multiple of hull SoA padding");
                if ((c.B3_MAX_HULL_VERTICES & (c.B3_HULL_SOA_PADDING - 1)) != 0) @compileError("must be multiple of hull SoA padding");
            }

            // B3_VALIDATE( earlyReturn == false ||
            //              centerDistance >= b3MaxFloat( res.faceA.separation, res.faceB.separation ) + radiusBound );

            // Gather edges of A that can feasibly create a separating axis that beats the maximum face separation.
            const halfEdgeCountA: usize = @intCast(hullA.edgeCount);
            const halfEdgesA = c.b3GetHullEdges(hullA);
            var edgeIndicesA: [NE]c_int = undefined;
            var na: c_int = 0;

            const halfEdgeCountB: usize = @intCast(hullB.edgeCount);
            const halfEdgesB = c.b3GetHullEdges(hullB);
            var edgeIndicesB: [c.B3_MAX_HULL_EDGES]c_int = undefined;
            var nb: c_int = 0;

            const maxFaceSeparation = c.b3MaxFloat(res.faceA.separation, res.faceB.separation);
            const boundSlack = radius - radiusBound;
            const thresholdA = if (earlyReturn) maxFaceSeparation + hullB.innerRadius - boundSlack else -inf;
            const thresholdB = if (earlyReturn) maxFaceSeparation + hullA.innerRadius - boundSlack else -inf;

            const centerBinA = c.b3Add(c.b3MulMV(R, hullB.center), xfB.p);
            const centerAinB = c.b3MulMV(invR, c.b3Sub(hullA.center, xfB.p));

            var planeDotA: [NF]f32 align(alignment) = undefined;
            var planeDotB: [NF]f32 align(alignment) = undefined;
            getFacePlaneSeparations(hullA, centerBinA, &planeDotA);
            getFacePlaneSeparations(hullB, centerAinB, &planeDotB);

            const cosinesA = c.b3GetHullEdgeCosines(hullA);
            const cosinesB = c.b3GetHullEdgeCosines(hullB);

            {
                var i: usize = 0;
                while (i < halfEdgeCountA) : (i += 2) {
                    const face1 = halfEdgesA[i].face;
                    const face2 = halfEdgesA[i + 1].face;
                    const cosine = cosinesA[i >> 1];
                    edgeIndicesA[@intCast(na)] = @intCast(i);
                    na += testEdgeCandidateSorted(planeDotA[face1], planeDotA[face2], cosine, thresholdA);
                }
            }

            {
                var i: usize = 0;
                while (i < halfEdgeCountB) : (i += 2) {
                    const face1 = halfEdgesB[i].face;
                    const face2 = halfEdgesB[i + 1].face;
                    const cosine = cosinesB[i >> 1];
                    edgeIndicesB[@intCast(nb)] = @intCast(i);
                    nb += testEdgeCandidateSorted(planeDotB[face1], planeDotB[face2], cosine, thresholdB);
                }
            }

            // Apply additional culling use the support points for the best face axes.
            // The support vertices of the best faces are points on the other hull, so an edge pair axis cannot
            // have a larger separation than the plane separation of these points over the arc of the edge.
            // This can slow down boxes so skip this if there are not enough edge candidates.
            if (earlyReturn and nb * ((na + 3) >> 2) >= edge_probe_min_tests) {
                const probeBound = maxFaceSeparation - (0.1 * cs.linearSlop() + 0.001 * c.b3AbsFloat(centerDistance + radius));

                const vertexB: usize = @intCast(if (res.faceA.indexB != c.B3_NULL_INDEX) res.faceA.indexB else seedVertexB);
                const probeB: Vec3 = .{ .x = vxB[vertexB], .y = vyB[vertexB], .z = vzB[vertexB] };
                getFacePlaneSeparations(hullA, c.b3Add(c.b3MulMV(R, probeB), xfB.p), &planeDotA);
                na = filterEdgeCandidates(hullA, &planeDotA, probeBound, &edgeIndicesA, na);

                const vertexA: usize = @intCast(if (res.faceB.indexA != c.B3_NULL_INDEX) res.faceB.indexA else seedVertexA);
                const probeA: Vec3 = .{ .x = vxA[vertexA], .y = vyA[vertexA], .z = vzA[vertexA] };
                getFacePlaneSeparations(hullB, c.b3MulMV(invR, c.b3Sub(probeA, xfB.p)), &planeDotB);
                nb = filterEdgeCandidates(hullB, &planeDotB, probeBound, &edgeIndicesB, nb);
            }

            if (na == 0 or nb == 0) {
                // No edge candidates found.
                return res;
            }

            // The alignments below are not necessary, but they don't hurt.

            // B face normals in A space, negated.
            var bFNx: [NF]f32 align(alignment) = undefined;
            var bFNy: [NF]f32 align(alignment) = undefined;
            var bFNz: [NF]f32 align(alignment) = undefined;

            // B vertices in A space, negated.
            var bWx: [NV]f32 align(alignment) = undefined;
            var bWy: [NV]f32 align(alignment) = undefined;
            var bWz: [NV]f32 align(alignment) = undefined;

            const faceStrideB: usize = @intCast(c.b3GetHullSoaStride(faceCountB));
            const nxB: [*]const f32 = c.b3GetHullSoaNormals(hullB);
            const nyB = nxB + faceStrideB;
            const nzB = nyB + faceStrideB;

            const wideFaceCountB = roundUpToWidth(faceCountB);
            negativeTransformFromSoA(R, xfB.p, nxB, nyB, nzB, wideFaceCountB, &bFNx, &bFNy, &bFNz, false);
            negativeTransformFromSoA(R, xfB.p, vxB, vyB, vzB, wideVertexCountB, &bWx, &bWy, &bWz, true);

            // Per A edge data, already in A's space so just gathered. n0 and n1 are the two face
            // normals, d the edge vector av1-av0, v0 the first vertex. Tol is the
            // parallel edge tolerance, scaled by the edge length.
            var aN0x: [NE]f32 align(alignment) = undefined;
            var aN0y: [NE]f32 align(alignment) = undefined;
            var aN0z: [NE]f32 align(alignment) = undefined;
            var aN1x: [NE]f32 align(alignment) = undefined;
            var aN1y: [NE]f32 align(alignment) = undefined;
            var aN1z: [NE]f32 align(alignment) = undefined;
            // dir = av1 - av0
            var aDx: [NE]f32 align(alignment) = undefined;
            var aDy: [NE]f32 align(alignment) = undefined;
            var aDz: [NE]f32 align(alignment) = undefined;
            var aV0x: [NE]f32 align(alignment) = undefined;
            var aV0y: [NE]f32 align(alignment) = undefined;
            var aV0z: [NE]f32 align(alignment) = undefined;
            var aTol: [NE]f32 align(alignment) = undefined;

            const squaredTol = c.B3_PARALLEL_EDGE_TOL * c.B3_PARALLEL_EDGE_TOL;
            const edgeCountA: usize = @intCast(na);
            for (0..edgeCountA) |k| {
                const edge = &halfEdgesA[@intCast(edgeIndicesA[k])];
                const twin = &halfEdgesA[@as(usize, @intCast(edgeIndicesA[k])) + 1];

                const A = planesA[edge.face].normal;
                const B = planesA[twin.face].normal;
                aN0x[k] = A.x;
                aN0y[k] = A.y;
                aN0z[k] = A.z;
                aN1x[k] = B.x;
                aN1y[k] = B.y;
                aN1z[k] = B.z;

                const v0 = edge.origin;
                const v1 = twin.origin;

                aDx[k] = vxA[v1] - vxA[v0];
                aDy[k] = vyA[v1] - vyA[v0];
                aDz[k] = vzA[v1] - vzA[v0];
                aV0x[k] = vxA[v0];
                aV0y[k] = vyA[v0];
                aV0z[k] = vzA[v0];

                aTol[k] = squaredTol * (aDx[k] * aDx[k] + aDy[k] * aDy[k] + aDz[k] * aDz[k]);
            }

            // Zero the tail lanes.
            const zeroV: Vec3W = .{ .X = zero, .Y = zero, .Z = zero };
            storeV(aN0x[edgeCountA..].ptr, aN0y[edgeCountA..].ptr, aN0z[edgeCountA..].ptr, zeroV);
            storeV(aN1x[edgeCountA..].ptr, aN1y[edgeCountA..].ptr, aN1z[edgeCountA..].ptr, zeroV);
            storeV(aDx[edgeCountA..].ptr, aDy[edgeCountA..].ptr, aDz[edgeCountA..].ptr, zeroV);
            storeV(aV0x[edgeCountA..].ptr, aV0y[edgeCountA..].ptr, aV0z[edgeCountA..].ptr, zeroV);

            store(aTol[edgeCountA..].ptr, zero);

            const linearSlop = cs.linearSlop();

            // The B3_SIMD_NONE scalar version of this loop is not ported: Zig runs the vector math on every target.

            // This tolerance can skip edges shorter than 1cm.
            const EPS = splat(-linearSlop * linearSlop);
            const INF = splat(inf);

            for (edgeIndicesB[0..@intCast(nb)]) |edgeIndexB| {
                const edge = &halfEdgesB[@intCast(edgeIndexB)];
                const twin = &halfEdgesB[@as(usize, @intCast(edgeIndexB)) + 1];
                const f0 = edge.face;
                const f1 = twin.face;
                const v0 = edge.origin;
                const v1 = twin.origin;

                const nC: Vec3 = .{ .x = bFNx[f0], .y = bFNy[f0], .z = bFNz[f0] };
                const nD: Vec3 = .{ .x = bFNx[f1], .y = bFNy[f1], .z = bFNz[f1] };
                const pB: Vec3 = .{ .x = bWx[v0], .y = bWy[v0], .z = bWz[v0] };
                const qB: Vec3 = .{ .x = bWx[v1], .y = bWy[v1], .z = bWz[v1] };

                const C = splatV(nC);
                const D = splatV(nD);
                const DC = splatV(c.b3Sub(qB, pB));
                const bv0 = splatV(pB);

                var i: usize = 0;
                while (i < edgeCountA) : (i += W) {
                    const n0 = loadV(aN0x[i..].ptr, aN0y[i..].ptr, aN0z[i..].ptr);
                    const n1 = loadV(aN1x[i..].ptr, aN1y[i..].ptr, aN1z[i..].ptr);
                    const d = loadV(aDx[i..].ptr, aDy[i..].ptr, aDz[i..].ptr);
                    const av0 = loadV(aV0x[i..].ptr, aV0y[i..].ptr, aV0z[i..].ptr);

                    const tol = load(aTol[i..].ptr);

                    // CBA = C.dir, DBA = D.dir, where dir = B_x_A
                    const CBA = dot(C, d);
                    const DBA = dot(D, d);
                    // ADC = n0.DC, BDC = n1.DC, where DC = D_x_C
                    const ADC = dot(n0, DC);
                    const BDC = dot(n1, DC);

                    // Gauss map arc crossing test, CBA*DBA<eps and ADC*BDC<eps and CBA*BDC<eps
                    const m1 = lessThan(CBA * DBA, EPS);
                    const m2 = lessThan(ADC * BDC, EPS);
                    const m3 = lessThan(CBA * BDC, EPS);

                    // Reject near parallel edges. The arc lerp is ill conditioned when both of B's normals are nearly
                    // perpendicular to edge A, a scale invariant sine threshold relative to the edge length.
                    const maxCD = max(CBA * CBA, DBA * DBA);
                    const notParallel = greaterThan(maxCD, tol);
                    const mask = andW(andW(m1, m2), andW(m3, notParallel));

                    // Most A-edges fail the Gauss test, so skip the divide, sqrt and support work when no
                    // lane passed.
                    if (anyTrue(mask) == false) {
                        continue;
                    }

                    // t = -CBA / (DBA - CBA)
                    const t = neg(CBA) / (DBA - CBA);

                    // normal = lerp(t, C, D) = C + (D-C)*t
                    var n = mulAddSV(C, t, subV(D, C));

                    // normalize
                    const len2 = dot(n, n);
                    const invLength = splat(1.0) / @sqrt(len2);
                    n = mulSV(invLength, n);

                    // support = dot(normal, av0 + bv0)
                    var support = dot(addV(av0, bv0), n);

                    // Lanes that fail the Gauss test can never win.
                    support = blend(INF, support, mask);
                    const separation = neg(support);

                    // Test all supports against the running best at once. If none beats it, skip the
                    // store and scalar reduction.
                    const improves = greaterThan(separation, splat(res.edge.separation));
                    if (anyTrue(improves) == false) {
                        continue;
                    }

                    const sA: [W]f32 = separation;
                    const nxA: [W]f32 = n.X;
                    const nyA: [W]f32 = n.Y;
                    const nzA: [W]f32 = n.Z;

                    // Reduce in lane order so ties keep the first edge and the early out takes the first
                    // improving support below zero. Padded tail lanes carry +INF support, so they never
                    // update or index edges out of range.
                    for (0..W) |lane| {
                        const s = sA[lane];
                        if (s > res.edge.separation) {
                            res.edge.normal = .{ .x = nxA[lane], .y = nyA[lane], .z = nzA[lane] };
                            res.edge.separation = s;

                            // Half edge index
                            res.edge.indexA = edgeIndicesA[i + lane];
                            res.edge.indexB = edgeIndexB;

                            if (s > speculativeDistance and earlyReturn) {
                                res.separatedFeature = c.b3_edgePairAxis;
                                return res;
                            }
                        }
                    }
                }
            }

            return res;
        }
    };
}

/// The number of edge pair tests needed to make the extra culling pass worthwhile.
const edge_probe_min_tests = 10;

const parallel_tol: f32 = 1e-4;

// Inscribed sphere edge test. https://box2d.org/posts/2026/09/inscribed-spheres/
// The implementation here is a mix of the versions from Cairn Overturf and Dirk Gregorius:
// https://gist.github.com/cairnc/dee7a2866da0709f2d9a77b6493b57b5
// https://gist.github.com/dgregorius/e6751b5c00937cd21af63cba3c53c861
// This benchmarks faster than the version from the blog post.
fn testEdgeCandidateSorted(a1: f32, a2: f32, cosine: f32, bound: f32) c_int {
    // We want to maximize
    //
    //   f(t) = dot(d, nlerp(n1, n2, t))
    //
    // over t in [0, 1], where
    //
    //   a1 = dot(n1, d)
    //   a2 = dot(n2, d)
    //   c  = dot(n1, n2).
    //
    // The maximum can occur either at an endpoint or at an interior
    // critical point where f'(t) = 0.

    // Since the endpoint values are a1 and a2, only the larger endpoint
    // needs to be tested against the bound.
    const hi = c.b3MaxFloat(a1, a2);
    const lo = c.b3MinFloat(a1, a2);
    const exterior: c_int = @intFromBool(hi >= bound);

    // Differentiating f(t) gives
    //
    //           a2 - c*a1 - (1 - c)*(a1 + a2)*t
    //   f'(t) = --------------------------------------
    //           ((1 - t)^2 + t^2 + 2*c*t*(1 - t))^(3/2)
    //
    // The denominator is positive and the numerator is linear in t.
    // An interior maximum therefore requires
    //
    //   f'(0) >= 0  ->  a2 >= c*a1
    //   f'(1) <= 0  ->  a1 >= c*a2.
    //
    // After sorting these become
    //
    //   hi >= c*lo
    //   lo >= c*hi.
    //
    // The second is always the stricter condition since
    //
    //   (hi - c*lo) - (lo - c*hi)
    //       = (1 + c)*(hi - lo) >= 0.
    //
    // Thus both conditions reduce to u >= 0.
    const u = lo - cosine * hi;
    const maxIsInterior: c_int = @intFromBool(u >= 0.0);

    // Solving f'(t) = 0 and evaluating f(t) at tmax gives
    //
    //   f(tmax)^2 =
    //       (a1^2 + a2^2 - 2*c*a1*a2) / (1 - c^2).
    //
    // After sorting,
    //
    //   hi^2 + lo^2 - 2*c*hi*lo
    //       = hi^2*(1 - c^2) + u^2.
    //
    // Let s = 1 - c^2 and rearrange f(tmax) >= bound:
    //
    //   u^2 >= (bound^2 - hi^2)*s.
    const s = 1.0 - cosine * cosine;
    const boundTerm = (bound - hi) * (bound + hi);
    const lhs = u * u;
    const rhs = boundTerm * s;
    const maxBeatsBound: c_int = @intFromBool(lhs >= rhs);

    // The interior expression contains 1 - c^2 in its denominator.
    // When this approaches zero the arc is degenerate or ill-conditioned,
    // so conservatively keep the edge as a candidate.
    const nearlyParallel: c_int = @intFromBool(s < parallel_tol);

    const interior = maxIsInterior & (maxBeatsBound | nearlyParallel);

    return exterior | interior;
}

test "wide lane operations match the SSE/AVX2 wrappers" {
    // Width 8 exists on x86 only (simd.zig has_width_8, wide8.zig). On aarch64 an
    // 8-lane vector aligns differently and Wide(8)'s C-layout check rightly refuses it.
    const widths = if (@import("simd.zig").has_width_8) [_]comptime_int{ 4, 8 } else [_]comptime_int{4};
    inline for (widths) |W| {
        const K = Wide(W);
        const nan = std.math.nan(f32);
        const a: K.FloatW = @splat(nan);
        const b: K.FloatW = @splat(1.0);
        // _mm_min_ps / _mm_max_ps return the second operand when either is NaN.
        try std.testing.expectEqual(@as(f32, 1.0), K.min(a, b)[0]);
        try std.testing.expect(std.math.isNan(K.min(b, a)[0]));
        try std.testing.expectEqual(@as(f32, 1.0), K.max(a, b)[0]);
        // Negate flips the sign of zero; abs clears it.
        try std.testing.expect(std.math.signbit(K.neg(K.zero)[0]));
        try std.testing.expect(!std.math.signbit(K.abs(K.neg(K.zero))[0]));
        // Transpose of the identity-indexed matrix.
        var rows: [W]K.FloatW = undefined;
        inline for (0..W) |i| inline for (0..W) |j| {
            rows[i][j] = @floatFromInt(i * W + j);
        };
        const cols = K.transpose(rows);
        inline for (0..W) |i| inline for (0..W) |j| {
            try std.testing.expectEqual(rows[i][j], cols[j][i]);
        };
        // The min-index reduction recovers the lane of the smallest value.
        var values: K.FloatW = @splat(3.0);
        values[W - 1] = 2.0;
        try std.testing.expectEqual(@as(c_int, W - 1), K.minIndex(K.embedIndex(values, 0, 7), 7));
    }
}
