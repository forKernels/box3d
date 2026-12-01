//! Port of src/sphere.c.
// Dirk Gregorius contributed portions of this code
const build_options = @import("build_options");
const base = @import("base.zig");
const c = base.c;
const Vec3 = c.b3Vec3;
const Sphere = c.b3Sphere;
const Transform = c.b3Transform;
const CastOutput = c.b3CastOutput;

/// B3_LINEAR_SLOP and B3_OVERLAP_SLOP: runtime calls in C, so translate-c cannot make them consts.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}
fn overlapSlop() f32 {
    return 0.1 * linearSlop();
}

pub export fn b3ComputeSphereMass(shape: *const Sphere, density: f32) c.b3MassData {
    const center = shape.center;
    const radius = shape.radius;

    const volume = @as(f32, 4.0) / 3.0 * c.B3_PI * radius * radius * radius;
    const mass = volume * density;
    const ixx = 0.4 * mass * radius * radius;

    // Inertia about the center of mass
    return .{ .mass = mass, .center = center, .inertia = c.b3MakeDiagonalMatrix(ixx, ixx, ixx) };
}

pub export fn b3ComputeSphereAABB(shape: *const Sphere, transform: Transform) c.b3AABB {
    const center = c.b3TransformPoint(transform, shape.center);
    const radius = shape.radius;
    const extent: Vec3 = .{ .x = radius, .y = radius, .z = radius };
    return .{ .lowerBound = c.b3Sub(center, extent), .upperBound = c.b3Add(center, extent) };
}

pub export fn b3ComputeSweptSphereAABB(shape: *const Sphere, xf1: Transform, xf2: Transform) c.b3AABB {
    const r: Vec3 = .{ .x = shape.radius, .y = shape.radius, .z = shape.radius };
    const center1 = c.b3TransformPoint(xf1, shape.center);
    const center2 = c.b3TransformPoint(xf2, shape.center);
    return .{ .lowerBound = c.b3Sub(c.b3Min(center1, center2), r), .upperBound = c.b3Add(c.b3Max(center1, center2), r) };
}

pub export fn b3OverlapSphere(shape: *const Sphere, shapeTransform: Transform, proxy: *const c.b3ShapeProxy) bool {
    const input: c.b3DistanceInput = .{
        .proxyA = .{ .points = &shape.center, .count = 1, .radius = shape.radius },
        .proxyB = proxy.*,
        .transform = c.b3InvMulTransforms(shapeTransform, c.b3Transform_identity),
        .useRadii = true,
    };

    var cache: c.b3SimplexCache = .{};
    const output = c.b3ShapeDistance(&input, &cache, null, 0);
    return output.distance < overlapSlop();
}

// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
pub export fn b3RayCastSphere(shape: *const Sphere, input: *const c.b3RayCastInput) CastOutput {
    if (build_options.assert) base.assert(c.b3IsValidRay(input));
    var output: CastOutput = .{};

    const p = shape.center;

    // Shift ray so sphere center is the origin
    const s = c.b3Sub(input.origin, p);

    const r = shape.radius;
    const rr = r * r;

    var length: f32 = undefined;
    const d = c.b3GetLengthAndNormalize(&length, input.translation);
    if (length == 0.0) {
        // zero length ray

        if (c.b3LengthSquared(s) < rr) {
            // initial overlap
            output.point = input.origin;
            output.hit = true;
        }

        return output;
    }

    // Find closest point on ray to origin

    // solve: dot(s + t * d, d) = 0
    const t = -c.b3Dot(s, d);

    // closest is the closest point on the line to the origin
    const closest = c.b3MulAdd(s, t, d);

    const cc = c.b3Dot(closest, closest);

    if (cc > rr) {
        // closest point is outside the sphere
        return output;
    }

    // Pythagoras
    const h = @sqrt(rr - cc);

    const fraction = t - h;

    if (fraction < 0.0 or input.maxFraction * length < fraction) {
        // intersection is point outside the range of the ray segment

        if (c.b3LengthSquared(s) < rr) {
            // initial overlap
            output.point = input.origin;
            output.hit = true;
        }

        return output;
    }

    const hitPoint = c.b3MulAdd(s, fraction, d);

    output.fraction = fraction / length;

    if (output.fraction > input.maxFraction) {
        c.b3Log("sphere input fraction = %g, output fraction = %g", @as(f64, input.maxFraction), @as(f64, output.fraction));
        output.fraction = input.maxFraction;
    }

    output.normal = c.b3Normalize(hitPoint);
    output.point = c.b3MulAdd(p, shape.radius, output.normal);
    output.hit = true;

    return output;
}

// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
// This will do interior hits.
pub export fn b3RayCastHollowSphere(sphere: *const Sphere, input: *const c.b3RayCastInput) CastOutput {
    const p = sphere.center;

    var output: CastOutput = .{};

    // Shift ray so sphere center is the origin
    const s = c.b3Sub(input.origin, p);
    const d = c.b3Normalize(input.translation);

    // Find closest point on ray to origin

    // solve: dot(s + t * d, d) = 0
    const t = -c.b3Dot(s, d);

    // closest is the closest point on the line to the origin
    const closest = c.b3MulAdd(s, t, d);

    const cc = c.b3Dot(closest, closest);
    const r = sphere.radius;
    const rr = r * r;

    if (cc > rr) {
        // closest point is outside the sphere
        return output;
    }

    // Pythagoras
    const h = @sqrt(rr - cc);

    var fraction = t - h;

    if (fraction < 0.0) fraction = t + h;

    if (fraction < 0.0) {
        // behind the ray
        return output;
    }

    if (fraction > input.maxFraction) return output;

    const hitPoint = c.b3MulAdd(s, fraction, d);

    output.fraction = fraction;
    output.normal = c.b3Normalize(hitPoint);
    output.point = c.b3MulAdd(p, sphere.radius, output.normal);
    output.hit = true;

    return output;
}

pub export fn b3ShapeCastSphere(sphere: *const Sphere, input: *const c.b3ShapeCastInput) CastOutput {
    const pairInput: c.b3ShapeCastPairInput = .{
        .proxyA = .{ .points = &sphere.center, .count = 1, .radius = sphere.radius },
        .proxyB = input.proxy,
        .transform = c.b3Transform_identity,
        .translationB = input.translation,
        .maxFraction = input.maxFraction,
        .canEncroach = input.canEncroach,
    };

    return c.b3ShapeCast(&pairInput);
}

pub export fn b3CollideMoverAndSphere(result: *c.b3PlaneResult, shape: *const Sphere, mover: *const c.b3Capsule) c_int {
    const totalRadius = mover.radius + shape.radius;
    const closest = c.b3PointToSegmentDistance(mover.center1, mover.center2, shape.center);

    // The normal points from the sphere toward the mover.
    var distance: f32 = undefined;
    var normal = c.b3GetLengthAndNormalize(&distance, c.b3Sub(closest, shape.center));

    if (distance > totalRadius) return 0;

    const slop = linearSlop();
    if (distance < slop) {
        // Deep overlap: the mover axis passes through the sphere center, so no
        // direction is preferred. Push perpendicular to the mover axis.
        var length: f32 = undefined;
        const axis = c.b3GetLengthAndNormalize(&length, c.b3Sub(mover.center2, mover.center1));
        normal = if (length > slop) c.b3Perp(axis) else c.b3Vec3_axisY;
        distance = 0.0;
    }

    const plane: c.b3Plane = .{ .normal = normal, .offset = totalRadius - distance };
    result.* = .{ .plane = plane, .point = shape.center, .triangleIndex = 0, .childIndex = 0, .materialIndex = 0 };
    return 1;
}
