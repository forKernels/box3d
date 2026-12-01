//! Port of src/capsule.c.
const std = @import("std");
const build_options = @import("build_options");
const base = @import("base.zig");
const c = base.c;
const Vec3 = c.b3Vec3;
const Capsule = c.b3Capsule;
const Transform = c.b3Transform;
const CastOutput = c.b3CastOutput;

/// B3_LINEAR_SLOP and B3_OVERLAP_SLOP: runtime calls in C, so translate-c cannot make them consts.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}
fn overlapSlop() f32 {
    return 0.1 * linearSlop();
}

pub export fn b3ComputeCapsuleMass(shape: *const Capsule, density: f32) c.b3MassData {
    const c1 = shape.center1;
    const c2 = shape.center2;
    const r = shape.radius;

    // Cylinder
    const cylinderHeight = c.b3Distance(c1, c2);
    const cylinderVolume = c.B3_PI * r * r * cylinderHeight;
    const cylinderMass = cylinderVolume * density;

    // Sphere
    const sphereVolume = (@as(f32, 4.0) / 3.0) * c.B3_PI * r * r * r;
    const sphereMass = sphereVolume * density;

    // Local accumulated inertia
    var inertia = c.b3AddMM(c.b3CylinderInertia(cylinderMass, r, cylinderHeight), c.b3SphereInertia(sphereMass, r));

    const steiner = 0.125 * sphereMass * (3.0 * r + 2.0 * cylinderHeight) * cylinderHeight;
    inertia.cx.x += steiner;
    inertia.cz.z += steiner;

    // Align capsule axis with chosen up-axis
    var rotation = c.b3Mat3_identity;
    if (cylinderHeight * cylinderHeight > 1000.0 * std.math.floatMin(f32)) {
        const direction = c.b3Normalize(c.b3Sub(c2, c1));
        const q = c.b3ComputeQuatBetweenUnitVectors(c.b3Vec3_axisY, direction);
        rotation = c.b3MakeMatrixFromQuat(q);
    }

    const mass = sphereMass + cylinderMass;
    const center = c.b3MulSV(0.5, c.b3Add(c1, c2));

    // Rotate the central inertia into the shape frame
    return .{ .mass = mass, .center = center, .inertia = c.b3MulMM(rotation, c.b3MulMM(inertia, c.b3Transpose(rotation))) };
}

pub export fn b3ComputeCapsuleAABB(shape: *const Capsule, transform: Transform) c.b3AABB {
    const r = shape.radius;

    const center1 = c.b3TransformPoint(transform, shape.center1);
    const center2 = c.b3TransformPoint(transform, shape.center2);
    const extent: Vec3 = .{ .x = r, .y = r, .z = r };

    return .{
        .lowerBound = c.b3Sub(c.b3Min(center1, center2), extent),
        .upperBound = c.b3Add(c.b3Max(center1, center2), extent),
    };
}

pub export fn b3ComputeSweptCapsuleAABB(shape: *const Capsule, xf1: Transform, xf2: Transform) c.b3AABB {
    const r: Vec3 = .{ .x = shape.radius, .y = shape.radius, .z = shape.radius };
    const a = c.b3TransformPoint(xf1, shape.center1);
    const b = c.b3TransformPoint(xf1, shape.center2);
    const cc = c.b3TransformPoint(xf2, shape.center1);
    const d = c.b3TransformPoint(xf2, shape.center2);

    return .{
        .lowerBound = c.b3Sub(c.b3Min(c.b3Min(a, b), c.b3Min(cc, d)), r),
        .upperBound = c.b3Add(c.b3Max(c.b3Max(a, b), c.b3Max(cc, d)), r),
    };
}

pub export fn b3OverlapCapsule(shape: *const Capsule, shapeTransform: Transform, proxy: *const c.b3ShapeProxy) bool {
    // center1 and center2 are adjacent: the capsule is a two point proxy.
    const input: c.b3DistanceInput = .{
        .proxyA = .{ .points = &shape.center1, .count = 2, .radius = shape.radius },
        .proxyB = proxy.*,
        .transform = c.b3InvMulTransforms(shapeTransform, c.b3Transform_identity),
        .useRadii = true,
    };

    var cache: c.b3SimplexCache = .{};
    const output = c.b3ShapeDistance(&input, &cache, null, 0);
    return output.distance < overlapSlop();
}

fn rayCastSphere(center: Vec3, radius: f32, input: *const c.b3RayCastInput) CastOutput {
    const sphere: c.b3Sphere = .{ .center = center, .radius = radius };
    return c.b3RayCastSphere(&sphere, input);
}

// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
pub export fn b3RayCastCapsule(shape: *const Capsule, input: *const c.b3RayCastInput) CastOutput {
    if (build_options.assert) base.assert(c.b3IsValidRay(input));

    const c1 = shape.center1;
    const c2 = shape.center2;
    const r = shape.radius;

    // Initialize result structure
    var output: CastOutput = .{};

    const d = c.b3Sub(c2, c1);

    // Fall back to sphere if the capsule is short
    const tol = 0.01 * linearSlop();
    const lengthSquared = c.b3LengthSquared(d);
    if (lengthSquared < tol * tol) {
        const sphereCenter = c.b3MulSV(0.5, c.b3Add(shape.center1, shape.center2));
        return rayCastSphere(sphereCenter, shape.radius, input);
    }

    // Vector from first center to ray origin.
    const s = c.b3Sub(input.origin, c1);

    // Capsule axis
    const length = @sqrt(lengthSquared);
    const axis = c.b3MulSV(1.0 / length, d);

    // Project ray origin onto capsule axis.
    const u = c.b3Dot(s, axis);

    // Closest point on infinite capsule axis, relative to c1.
    const closest = c.b3MulSV(u, axis);

    // Vector from closest point to ray origin
    const sc = c.b3Sub(s, closest);

    // Squared distance from ray origin to capsule axis
    const sc2 = c.b3LengthSquared(sc);

    // Is the ray origin within the infinite cylinder along the capsule axis?
    if (sc2 < r * r) {
        // Clamped barycentric coordinate of ray origin projected onto capsule axis.
        const uClamped = c.b3ClampFloat(u, 0.0, length);

        // The closest point on the bounded capsule segment, relative to c1.
        const cp = c.b3MulSV(uClamped, axis);

        // Vector from ray origin to closest point on segment.
        const scp = c.b3Sub(s, cp);

        // Squared distance of ray origin from capsule segment.
        const scp2 = c.b3LengthSquared(scp);

        // Is the ray origin within the capsule?
        if (scp2 < r * r) {
            output.hit = true;
            output.point = input.origin;
            return output;
        }

        // The ray can hit an endcap.
        return rayCastSphere(c.b3Add(c1, cp), r, input);
    }

    // Ray axis. A zero length ray reaching here starts outside the capsule, so it misses.
    // Same zero length convention as b3RayCastSphere.
    const dr = input.translation;
    var rayLength: f32 = undefined;
    const rayAxis = c.b3GetLengthAndNormalize(&rayLength, dr);
    if (rayLength == 0.0) return output;

    // Barycentric coordinate of ray end point.
    const v = u + input.maxFraction * c.b3Dot(dr, axis);

    // Early out: does the projected ray fall outside the capsule?
    if ((u < -r and v < -r) or (length + r < u and length + r < v)) return output;

    // Compute the closest point between the ray segment and the capsule segment.
    // See Real-Time Collision Detection, section 5.1.9

    // Closest point on capsule : a1 = segment unit axis, t1 = unknown fraction
    // p1 = t1 * a1

    // Closet point on ray : a2 = ray unit axis, t2 = unknown fraction
    // p2 = s + t2 * a2

    // Closest point perpendicularity conditions.
    // dot(p2 - p1, a1) = 0
    // dot(p2 - p1, a2) = 0

    // Expand
    // dot(t1 * a1 - s - t2 * a2, a1) = 0
    // dot(t1 * a1 - s - t2 * a2, a2) = 0

    // Expand
    // t1 - dot(s, a1) - t2 * dot(a1, a2) = 0
    // t1 * dot(a1, a2) - dot(s, a2) - t2 = 0

    // Group : a12 = dot(a1, a2), sa1 = dot(s, a1), sa2 = dot(s, a2)
    // t1       - a12 * t2 = sa1
    // a12 * t1 -       t2 = sa2

    // Solve
    // https://en.wikipedia.org/wiki/Cramer%27s_rule
    // I've flipped the signs of the numerator and denominator to give a positive determinant.
    // det = 1 - a12 * a12
    // t1 = (sa1 - a12 * sa2) / det
    // t2 = (a12 * sa1 - sa2) / det

    const a1 = axis;
    const a2 = rayAxis;
    const a12 = c.b3Dot(a1, a2);

    // Ray distance to the near intersection with the infinite cylinder. Length units.
    var tr: f32 = undefined;

    const det = 1.0 - a12 * a12;
    if (det < std.math.floatEps(f32)) {
        // Solve the 2D problem of ray versus circle starting at the ray origin, where the circle is
        // the axial view of the infinite capsule cylinder. This works well when the ray origin is
        // not too far from the capsule axis.

        // Instead of a cross product, subtract the parallel part to get a perpendicular vector. Non-dimensional.
        const perp = c.b3MulSub(a2, a12, a1);
        const perp2 = c.b3LengthSquared(perp);

        // Project to origin to infinite capsule axis vector onto the perpendicular vector. beta has length units.
        const beta = c.b3Dot(sc, perp);

        // Setup quadratic root finder.
        const gamma = sc2 - r * r;

        // Discriminant
        const disc = beta * beta - perp2 * gamma;

        // Casting away from the axis, or the perpendicular gap never closes to the radius.
        if (beta >= 0.0 or disc < 0.0) return output;

        // Quadratic near root. Expressed in an alternate form to avoid the (-beta - sqrt) cancellation as
        // the ray nears parallel.
        tr = gamma / (-beta + @sqrt(disc));
    } else {
        // Ray and capsules axes are not parallel.

        // Closest points between the infinite ray and the infinite capsule axis.
        const invDet = 1.0 / det;
        const sa1 = u;
        const sa2 = c.b3Dot(s, a2);

        const t1 = (sa1 - a12 * sa2) * invDet;
        const t2 = (a12 * sa1 - sa2) * invDet;

        // Closest points
        const p1 = c.b3MulSV(t1, a1);
        const p2 = c.b3MulAdd(s, t2, a2);

        // Vector from closest point on infinite capsule to infinite ray.
        const g = c.b3Sub(p2, p1);

        const g2 = c.b3LengthSquared(g);
        if (g2 > r * r) {
            // Early out: closest point on infinite ray is outside infinite cylinder.
            return output;
        }

        // Intersect the infinite ray with the infinite cylinder. Like ray versus sphere this is done
        // relative to the closest point to avoid round-off errors. Length units, not a fraction.
        // https://en.wikipedia.org/wiki/Line-cylinder_intersection
        const h = @sqrt((r * r - g2) * invDet);

        tr = t2 - h;
    }

    // Outside ray?
    if (tr < 0.0 or input.maxFraction * rayLength < tr) return output;

    // The corresponding distance on the capsule axis. Length units.
    const tc = u + tr * a12;

    // Outside c1 end? Ray cast sphere 1.
    if (tc < 0.0) return rayCastSphere(c1, r, input);

    // Outside c2 end? Ray cast sphere 2.
    if (length < tc) return rayCastSphere(c2, r, input);

    // Hit point on capsule side, relative to c1.
    const p = c.b3MulAdd(s, tr, rayAxis);

    // Hit normal.
    const normal = c.b3Normalize(c.b3MulSub(p, tc, axis));

    output.point = c.b3Add(c1, p);
    output.normal = normal;
    output.fraction = c.b3ClampFloat(tr / rayLength, 0.0, input.maxFraction);
    output.hit = true;
    return output;
}

pub export fn b3ShapeCastCapsule(capsule: *const Capsule, input: *const c.b3ShapeCastInput) CastOutput {
    const pairInput: c.b3ShapeCastPairInput = .{
        .proxyA = .{ .points = &capsule.center1, .count = 2, .radius = capsule.radius },
        .proxyB = input.proxy,
        .transform = c.b3Transform_identity,
        .translationB = input.translation,
        .maxFraction = input.maxFraction,
        .canEncroach = input.canEncroach,
    };

    return c.b3ShapeCast(&pairInput);
}

pub export fn b3CollideMoverAndCapsule(result: *c.b3PlaneResult, shape: *const Capsule, mover: *const Capsule) c_int {
    const totalRadius = mover.radius + shape.radius;

    const approach = c.b3SegmentDistance(shape.center1, shape.center2, mover.center1, mover.center2);

    // The normal points from the shape toward the mover.
    var distance: f32 = undefined;
    var normal = c.b3GetLengthAndNormalize(&distance, c.b3Sub(approach.point2, approach.point1));

    if (distance > totalRadius) return 0;

    const slop = linearSlop();
    if (distance < slop) {
        // Deep overlap: the core segments intersect. Pick an arbitrary direction perpendicular
        // the to capsule axis.
        var moverLength: f32 = undefined;
        const moverAxis = c.b3GetLengthAndNormalize(&moverLength, c.b3Sub(mover.center2, mover.center1));
        normal = if (moverLength > slop) c.b3Perp(moverAxis) else c.b3Vec3_axisY;
        distance = 0.0;
    }

    const plane: c.b3Plane = .{ .normal = normal, .offset = totalRadius - distance };
    result.* = .{ .plane = plane, .point = approach.point1, .triangleIndex = 0, .childIndex = 0, .materialIndex = 0 };
    return 1;
}
