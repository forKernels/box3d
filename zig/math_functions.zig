//! Port of src/math_functions.c. The inline math stays in math_functions.h.
const std = @import("std");
const base = @import("base.zig");
const c = base.c;

const Vec3 = c.b3Vec3;
const Quat = c.b3Quat;
const Matrix3 = c.b3Matrix3;
const SegmentDistanceResult = c.b3SegmentDistanceResult;
const TrianglePoint = c.b3TrianglePoint;

const flt_epsilon = std.math.floatEps(f32); // FLT_EPSILON
const flt_min = std.math.floatMin(f32); // FLT_MIN

/// B3_HUGE: 100000.0f * b3GetLengthUnitsPerMeter() (translate-c cannot make the call a constant).
fn huge() f32 {
    return 100000.0 * c.b3GetLengthUnitsPerMeter();
}

pub export fn b3IsValidFloat(a: f32) bool {
    if (std.math.isNan(a)) {
        return false;
    }

    if (std.math.isInf(a)) {
        return false;
    }

    return true;
}

pub export fn b3IsValidVec3(a: Vec3) bool {
    if (std.math.isNan(a.x) or std.math.isNan(a.y) or std.math.isNan(a.z)) {
        return false;
    }

    if (std.math.isInf(a.x) or std.math.isInf(a.y) or std.math.isInf(a.z)) {
        return false;
    }

    return true;
}

pub export fn b3IsValidQuat(a: Quat) bool {
    if (std.math.isNan(a.v.x) or std.math.isNan(a.v.y) or std.math.isNan(a.v.z) or std.math.isNan(a.s)) {
        return false;
    }

    if (std.math.isInf(a.v.x) or std.math.isInf(a.v.y) or std.math.isInf(a.v.z) or std.math.isInf(a.s)) {
        return false;
    }

    return c.b3IsNormalizedQuat(a);
}

pub export fn b3IsValidTransform(a: c.b3Transform) bool {
    return b3IsValidVec3(a.p) and b3IsValidQuat(a.q);
}

pub export fn b3IsValidMatrix3(a: Matrix3) bool {
    return b3IsValidVec3(a.cx) and b3IsValidVec3(a.cy) and b3IsValidVec3(a.cz);
}

pub export fn b3IsValidAABB(a: c.b3AABB) bool {
    if (b3IsValidVec3(a.lowerBound) == false) {
        return false;
    }

    if (b3IsValidVec3(a.upperBound) == false) {
        return false;
    }

    if (a.lowerBound.x > a.upperBound.x) {
        return false;
    }

    if (a.lowerBound.y > a.upperBound.y) {
        return false;
    }

    if (a.lowerBound.z > a.upperBound.z) {
        return false;
    }

    return true;
}

/// Both bounds within +-B3_HUGE (shared by b3IsBoundedAABB and b3IsSaneAABB).
fn isBounded(a: c.b3AABB) bool {
    if (a.lowerBound.x < -huge() or a.lowerBound.y < -huge() or a.lowerBound.z < -huge()) {
        return false;
    }

    if (a.upperBound.x > huge() or a.upperBound.y > huge() or a.upperBound.z > huge()) {
        return false;
    }

    return true;
}

pub export fn b3IsBoundedAABB(a: c.b3AABB) bool {
    return isBounded(a);
}

pub export fn b3IsSaneAABB(a: c.b3AABB) bool {
    if (b3IsValidAABB(a) == false) {
        return false;
    }

    return isBounded(a);
}

pub export fn b3IsValidPlane(a: c.b3Plane) bool {
    if (b3IsValidVec3(a.normal) == false) {
        return false;
    }

    if (c.b3IsNormalized(a.normal) == false) {
        return false;
    }

    return b3IsValidFloat(a.offset);
}

pub export fn b3IsValidPosition(p: c.b3Pos) bool {
    if (std.math.isNan(p.x) or std.math.isNan(p.y) or std.math.isNan(p.z)) {
        return false;
    }

    if (std.math.isInf(p.x) or std.math.isInf(p.y) or std.math.isInf(p.z)) {
        return false;
    }

    return true;
}

pub export fn b3IsValidWorldTransform(t: c.b3WorldTransform) bool {
    return b3IsValidPosition(t.p) and b3IsValidQuat(t.q);
}

/// Approximate cosine and sine for determinism. In my testing cosf and sinf produced
/// the same results on x64 and ARM using MSVC, GCC, and Clang. However, I don't trust
/// this result.
/// https://en.wikipedia.org/wiki/Bh%C4%81skara_I%27s_sine_approximation_formula
pub export fn b3ComputeCosSin(radians: f32) c.b3CosSin {
    const pi = c.B3_PI;
    const x = c.b3UnwindAngle(radians);
    const pi2 = pi * pi;

    // cosine needs angle in [-pi/2, pi/2]
    var cosine: f32 = undefined;
    if (x < -0.5 * pi) {
        const y = x + pi;
        const y2 = y * y;
        cosine = -(pi2 - 4.0 * y2) / (pi2 + y2);
    } else if (x > 0.5 * pi) {
        const y = x - pi;
        const y2 = y * y;
        cosine = -(pi2 - 4.0 * y2) / (pi2 + y2);
    } else {
        const y2 = x * x;
        cosine = (pi2 - 4.0 * y2) / (pi2 + y2);
    }

    // sine needs angle in [0, pi]
    var sine: f32 = undefined;
    if (x < 0.0) {
        const y = x + pi;
        sine = -16.0 * y * (pi - y) / (5.0 * pi2 - 4.0 * y * (pi - y));
    } else {
        sine = 16.0 * x * (pi - x) / (5.0 * pi2 - 4.0 * x * (pi - x));
    }

    const mag = @sqrt(sine * sine + cosine * cosine);
    const invMag: f32 = if (mag > 0.0) 1.0 / mag else 0.0;
    return .{ .cosine = cosine * invMag, .sine = sine * invMag };
}

pub export fn b3MakeQuatFromMatrix(m: *const Matrix3) Quat {
    const c1 = m.cx;
    const c2 = m.cy;
    const c3 = m.cz;

    var q: Quat = undefined;

    const trace = m.cx.x + m.cy.y + m.cz.z;
    if (trace >= 0.0) {
        q.v.x = c2.z - c3.y;
        q.v.y = c3.x - c1.z;
        q.v.z = c1.y - c2.x;
        q.s = trace + 1.0;
    } else {
        if (c1.x > c2.y and c1.x > c3.z) {
            q.v.x = c1.x - c2.y - c3.z + 1.0;
            q.v.y = c2.x + c1.y;
            q.v.z = c3.x + c1.z;
            q.s = c2.z - c3.y;
        } else if (c2.y > c3.z) {
            q.v.x = c1.y + c2.x;
            q.v.y = c2.y - c3.z - c1.x + 1.0;
            q.v.z = c3.y + c2.z;
            q.s = c3.x - c1.z;
        } else {
            q.v.x = c1.z + c3.x;
            q.v.y = c2.z + c3.y;
            q.v.z = c3.z - c1.x - c2.y + 1.0;
            q.s = c1.y - c2.x;
        }
    }

    // The algorithm is simplified and made more accurate by normalizing at the end
    return c.b3NormalizeQuat(q);
}

pub export fn b3ComputeQuatBetweenUnitVectors(v1: Vec3, v2: Vec3) Quat {
    base.assert(c.b3IsNormalized(v1));
    base.assert(c.b3IsNormalized(v2));

    var out: Quat = undefined;

    const m = c.b3Lerp(v1, v2, 0.5);
    const tolerance = 100.0 * flt_epsilon;
    if (c.b3LengthSquared(m) > tolerance * tolerance) {
        out.v = c.b3Cross(v1, m);
        out.s = c.b3Dot(v1, m);
    } else {
        // Anti-parallel: Use a perpendicular vector
        if (c.b3AbsFloat(v1.x) > 0.5) {
            out.v.x = v1.y;
            out.v.y = -v1.x;
            out.v.z = 0.0;
        } else {
            out.v.x = 0.0;
            out.v.y = v1.z;
            out.v.z = -v1.y;
        }

        out.s = 0.0;
    }

    // The algorithm is simplified and made more accurate by normalizing at the end
    return c.b3NormalizeQuat(out);
}

fn segmentResult(p1: Vec3, s1: f32, d1: Vec3, p2: Vec3, s2: f32, d2: Vec3) SegmentDistanceResult {
    var result: SegmentDistanceResult = undefined;
    result.point1 = c.b3MulAdd(p1, s1, d1);
    result.fraction1 = s1;
    result.point2 = c.b3MulAdd(p2, s2, d2);
    result.fraction2 = s2;
    return result;
}

pub export fn b3LineDistance(p1: Vec3, d1: Vec3, p2: Vec3, d2: Vec3) SegmentDistanceResult {
    // Solve A*x = b
    const a11 = c.b3Dot(d1, d1);
    const a12 = -c.b3Dot(d1, d2);
    const a21 = c.b3Dot(d2, d1);
    const a22 = -c.b3Dot(d2, d2);

    const w = c.b3Sub(p1, p2);
    const b1 = -c.b3Dot(d1, w);
    const b2 = -c.b3Dot(d2, w);

    const det = a11 * a22 - a12 * a21;
    if (det * det < 1000.0 * flt_min) {
        // Lines are parallel - project p2 onto line L1: x1 = p1 + s1 * d1
        const s1 = c.b3Dot(c.b3Sub(p2, p1), d1) / c.b3Dot(d1, d1);
        const s2: f32 = 0.0;
        return segmentResult(p1, s1, d1, p2, s2, d2);
    }

    const s1 = (a22 * b1 - a12 * b2) / det;
    const s2 = (a11 * b2 - a21 * b1) / det;
    return segmentResult(p1, s1, d1, p2, s2, d2);
}

pub export fn b3SegmentDistance(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) SegmentDistanceResult {
    var result: SegmentDistanceResult = undefined;

    const d1 = c.b3Sub(q1, p1);
    const d2 = c.b3Sub(q2, p2);
    const r = c.b3Sub(p1, p2);

    const a = c.b3Dot(d1, d1);
    const b = c.b3Dot(d1, d2);
    const cr = c.b3Dot(d1, r);
    const e = c.b3Dot(d2, d2);
    const f = c.b3Dot(d2, r);

    // Check if one of the segments degenerates into a point
    if (a < 100.0 * flt_epsilon and e < 100.0 * flt_epsilon) {
        // Both segments degenerate into points
        result.point1 = p1;
        result.fraction1 = 0.0;
        result.point2 = p2;
        result.fraction2 = 0.0;

        return result;
    }

    if (a < 100.0 * flt_epsilon) {
        // First segment degenerates into a point
        const s2 = c.b3ClampFloat(f / e, 0.0, 1.0);

        result.point1 = p1;
        result.fraction1 = 0.0;
        result.point2 = c.b3MulAdd(p2, s2, d2);
        result.fraction2 = s2;

        return result;
    }

    if (e < 100.0 * flt_epsilon) {
        // Second segment degenerates into a point
        const s1 = c.b3ClampFloat(-cr / a, 0.0, 1.0);

        result.point1 = c.b3MulAdd(p1, s1, d1);
        result.fraction1 = s1;
        result.point2 = p2;
        result.fraction2 = 0.0;

        return result;
    }

    // Non-degenerate case
    const denom = a * e - b * b;
    var s1: f32 = if (denom > 1000.0 * flt_min) c.b3ClampFloat((b * f - cr * e) / denom, 0.0, 1.0) else 0.0;
    var s2 = (b * s1 + f) / e;

    // Clamp lambda2 and recompute lambda1 if necessary
    if (s2 < 0.0) {
        s1 = c.b3ClampFloat(-cr / a, 0.0, 1.0);
        s2 = 0.0;
    } else if (s2 > 1.0) {
        s1 = c.b3ClampFloat((b - cr) / a, 0.0, 1.0);
        s2 = 1.0;
    }

    return segmentResult(p1, s1, d1, p2, s2, d2);
}

pub export fn b3PointToSegmentDistance(a: Vec3, b: Vec3, q: Vec3) Vec3 {
    const ab = c.b3Sub(b, a);
    const aq = c.b3Sub(q, a);

    var alpha = c.b3Dot(ab, aq);

    if (alpha <= 0.0) {
        // q projects outside interval [a, b] on the side of a
        return a;
    }

    const denominator = c.b3Dot(ab, ab);
    if (alpha > denominator) {
        // q projects outside interval [a, b] on the side of b
        return b;
    }

    // q projects inside interval [a, b]
    alpha /= denominator;
    return c.b3MulAdd(a, alpha, ab);
}

/// Real-Time Collision Detection p141.
pub export fn b3ClosestPointOnTriangle(a: Vec3, b: Vec3, cv: Vec3, p: Vec3) TrianglePoint {
    // Check if P lies in vertex region of A
    const ab = c.b3Sub(b, a);
    const ac = c.b3Sub(cv, a);
    const ap = c.b3Sub(p, a);

    const d1 = c.b3Dot(ab, ap);
    const d2 = c.b3Dot(ac, ap);
    if (d1 <= 0.0 and d2 <= 0.0) {
        return .{ .point = a, .feature = c.b3_featureVertex1 };
    }

    // Check if P lies in vertex region of B
    const bp = c.b3Sub(p, b);

    const d3 = c.b3Dot(ab, bp);
    const d4 = c.b3Dot(ac, bp);
    if (d3 >= 0.0 and d4 <= d3) {
        return .{ .point = b, .feature = c.b3_featureVertex2 };
    }

    // Check if P lies in edge region AB
    const vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0) {
        const t = d1 / (d1 - d3);
        return .{ .point = c.b3MulAdd(a, t, ab), .feature = c.b3_featureEdge1 };
    }

    // Check if P lies in vertex region of C
    const cp = c.b3Sub(p, cv);

    const d5 = c.b3Dot(ab, cp);
    const d6 = c.b3Dot(ac, cp);
    if (d6 >= 0.0 and d5 <= d6) {
        return .{ .point = cv, .feature = c.b3_featureVertex3 };
    }

    // Check if P lies in edge region AC
    const vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0) {
        const t = d2 / (d2 - d6);
        return .{ .point = c.b3MulAdd(a, t, ac), .feature = c.b3_featureEdge3 };
    }

    // Check if P lies in edge region of BC
    const va = d3 * d6 - d5 * d4;
    if (va <= 0.0 and d4 >= d3 and d5 >= d6) {
        const bc = c.b3Sub(cv, b);

        const t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return .{ .point = c.b3MulAdd(b, t, bc), .feature = c.b3_featureEdge2 };
    }

    // P inside face region ABC
    const t1 = vb / (va + vb + vc);
    const t2 = vc / (va + vb + vc);

    var q = c.b3MulAdd(a, t1, ab);
    q = c.b3MulAdd(q, t2, ac);
    return .{ .point = q, .feature = c.b3_featureTriangleFace };
}

pub export fn b3SphereInertia(mass: f32, radius: f32) Matrix3 {
    const i = 0.4 * mass * radius * radius;
    return c.b3MakeDiagonalMatrix(i, i, i);
}

pub export fn b3CylinderInertia(mass: f32, radius: f32, height: f32) Matrix3 {
    const ixx = mass * (3.0 * radius * radius + height * height) / 12.0;
    const iyy = 0.5 * mass * radius * radius;
    return c.b3MakeDiagonalMatrix(ixx, iyy, ixx);
}

pub export fn b3BoxInertia(mass: f32, min: Vec3, max: Vec3) Matrix3 {
    const delta = c.b3Sub(max, min);
    const ixx = mass * (delta.y * delta.y + delta.z * delta.z) / 12.0;
    const iyy = mass * (delta.x * delta.x + delta.z * delta.z) / 12.0;
    const izz = mass * (delta.x * delta.x + delta.y * delta.y) / 12.0;

    return c.b3MakeDiagonalMatrix(ixx, iyy, izz);
}

/// https://en.wikipedia.org/wiki/Parallel_axis_theorem
pub export fn b3Steiner(mass: f32, origin: Vec3) Matrix3 {
    // Usage: Io = Ic + Is and Ic = Io - Is
    const ixx = mass * (origin.y * origin.y + origin.z * origin.z);
    const iyy = mass * (origin.x * origin.x + origin.z * origin.z);
    const izz = mass * (origin.x * origin.x + origin.y * origin.y);
    const ixy = -mass * origin.x * origin.y;
    const ixz = -mass * origin.x * origin.z;
    const iyz = -mass * origin.y * origin.z;

    // Write
    var out: Matrix3 = undefined;
    out.cx.x = ixx;
    out.cy.x = ixy;
    out.cz.x = ixz;
    out.cx.y = ixy;
    out.cy.y = iyy;
    out.cz.y = iyz;
    out.cx.z = ixz;
    out.cy.z = iyz;
    out.cz.z = izz;

    return out;
}

pub export fn b3IsValidRay(input: *const c.b3RayCastInput) bool {
    const isValid = b3IsValidVec3(input.origin) and b3IsValidVec3(input.translation) and
        b3IsValidFloat(input.maxFraction) and 0.0 <= input.maxFraction and input.maxFraction < huge();
    return isValid;
}
