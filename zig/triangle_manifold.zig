//! Port of src/triangle_manifold.c: contact manifolds of a mesh triangle against a sphere,
//! capsule or hull, the triangle in the local space of the other shape.
const std = @import("std");
const build_options = @import("build_options");
const base = @import("base.zig");
const c = base.c;

const Vec3 = c.b3Vec3;
const Plane = c.b3Plane;
const Manifold = c.b3LocalManifold;
const ClipVertex = c.b3ClipVertex;
const SeparatingAxis = c.b3SeparatingAxis;
const SATCache = c.b3SATCache;
const Hull = c.b3HullData;

const flt_max = std.math.floatMax(f32);
const flt_min = std.math.floatMin(f32);
const flt_epsilon = std.math.floatEps(f32);
const infinity = std.math.inf(f32);
const max_clip_points = c.B3_MAX_CLIP_POINTS;

/// B3_ENABLE_VALIDATION is 0 in the C (NDEBUG); -Dassert=true checks B3_VALIDATE here too.
const validation = build_options.assert;

// constants.h scales these by b3GetLengthUnitsPerMeter() at run time, so translate-c cannot
// make them comptime constants.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

fn speculativeDistance() f32 {
    return 4.0 * linearSlop();
}

fn meshRestOffset() f32 {
    return 1.0 * linearSlop();
}

/// Clip buffers left uninitialized as in the C: ReleaseSafe would otherwise fill `undefined`
/// with 0xaa, kilobytes per triangle pair. Only entries below the point count are read.
inline fn uninit(comptime T: type) T {
    @setRuntimeSafety(false);
    var s: T = undefined;
    _ = &s;
    return s;
}

// cosine of hull normal versus edge axis tolerance.
const crossing_tolerance: f32 = 0.1;

const TriangleData = struct {
    v1: Vec3,
    v2: Vec3,
    v3: Vec3,
    e1: Vec3,
    e2: Vec3,
    e3: Vec3,
    plane: Plane,
};

// Indexed by the 3-bit vertex mask
const triangle_features = [8]c.b3TriangleFeature{
    c.b3_featureNone, // 000  (unreachable)
    c.b3_featureVertex1, // 001
    c.b3_featureVertex2, // 010
    c.b3_featureEdge1, // 011  v1,v2
    c.b3_featureVertex3, // 100
    c.b3_featureEdge3, // 101  v1,v3
    c.b3_featureEdge2, // 110  v2,v3
    c.b3_featureTriangleFace, // 111
};

const edge_features = [3]c.b3TriangleFeature{ c.b3_featureEdge1, c.b3_featureEdge2, c.b3_featureEdge3 };

fn getTriangleFeature(cache: *const c.b3SimplexCache) c.b3TriangleFeature {
    const count = cache.count;
    base.assert(0 < count and count < 4);

    // Bit i set means triangle vertex i participates in the simplex.
    var mask: u32 = 0;
    for (cache.indexA[0..count]) |index| {
        base.assert(index < 3);
        mask |= @as(u32, 1) << @intCast(index);
    }

    return triangle_features[mask];
}

pub export fn b3CollideTriangleAndSphere(manifold: *Manifold, capacity: c_int, triangleA: [*]const Vec3, sphereB: *const c.b3Sphere) void {
    manifold.pointCount = 0;

    if (capacity == 0) {
        return;
    }

    const center = sphereB.center;
    const v1 = triangleA[0];
    const v2 = triangleA[1];
    const v3 = triangleA[2];
    const plane = c.b3MakePlaneFromPoints(v1, v2, v3);

    const offset = c.b3PlaneSeparation(plane, center);
    if (offset < 0.0) {
        // Cull back side collision
        return;
    }

    const radius = sphereB.radius;

    // Closest point on triangle to sphere center
    const closest = c.b3ClosestPointOnTriangle(v1, v2, v3, center);

    // Test separating axis
    const squaredDistance = c.b3DistanceSquared(closest.point, center);
    const maxDistance = radius + speculativeDistance();
    if (squaredDistance > maxDistance * maxDistance) {
        return;
    }

    const distance = @sqrt(squaredDistance);

    // Normal points from triangle to sphere
    const normal = if (distance * distance > 1000.0 * flt_min)
        c.b3MulSV(1.0 / distance, c.b3Sub(center, closest.point))
    else
        c.b3Normalize(c.b3Cross(c.b3Sub(v2, v1), c.b3Sub(v3, v1)));

    // contact point mid-way
    // p = 0.5 * (c + q) - 0.5 * r * n
    const contactPoint = c.b3MulSV(0.5, c.b3Add(c.b3Sub(center, c.b3MulSV(radius, normal)), closest.point));

    manifold.normal = normal;
    manifold.pointCount = 1;
    manifold.feature = closest.feature;

    const mp = &manifold.points[0];
    mp.point = contactPoint;
    mp.separation = distance - radius;
    mp.pair = c.b3FeaturePair_single;
}

fn clipSegmentToTriangleFace(segment: *[2]ClipVertex, points: [*]const Vec3, plane: Plane) bool {
    var vertex1 = points[2];
    for (points[0..3]) |vertex2| {
        const tangent = c.b3Normalize(c.b3Sub(vertex2, vertex1));
        const binormal = c.b3Cross(tangent, plane.normal);

        const clipPlane = c.b3MakePlaneFromNormalAndPoint(binormal, vertex1);

        var vertexCount: usize = 0;
        const p1 = segment[0];
        const p2 = segment[1];

        const distance1 = c.b3PlaneSeparation(clipPlane, p1.position);
        const distance2 = c.b3PlaneSeparation(clipPlane, p2.position);

        // If the points are behind the plane
        if (distance1 <= 0.0) {
            segment[vertexCount] = p1;
            vertexCount += 1;
        }
        if (distance2 <= 0.0) {
            segment[vertexCount] = p2;
            vertexCount += 1;
        }

        // If the points are on different sides of the plane
        if ((distance1 > 0.0) != (distance2 > 0.0)) {
            // Find intersection point of edge and plane
            const t = distance1 / (distance1 - distance2);
            segment[vertexCount].position = c.b3Lerp(p1.position, p2.position, t);
            segment[vertexCount].pair = if (distance1 > 0.0) p1.pair else p2.pair;
            vertexCount += 1;
        }

        if (vertexCount != 2) {
            return false;
        }

        vertex1 = vertex2;
    }

    return true;
}

fn queryTriangleFaceAndCapsule(plane: Plane, capsule: *const c.b3Capsule) SeparatingAxis {
    const separation1 = c.b3PlaneSeparation(plane, capsule.center1);
    const separation2 = c.b3PlaneSeparation(plane, capsule.center2);

    if (separation1 < separation2) {
        return .{ .normal = plane.normal, .separation = separation1, .indexA = 0, .indexB = 0 };
    }

    return .{ .normal = plane.normal, .separation = separation2, .indexA = 0, .indexB = 1 };
}

fn queryTriangleAndCapsuleEdges(vertices: [*]const Vec3, plane: Plane, capsule: *const c.b3Capsule) SeparatingAxis {
    // Work in the local space of the capsule
    const p1 = capsule.center1;
    const p2 = capsule.center2;
    const capsuleEdge = c.b3Sub(p2, p1);

    // Find axis of minimum penetration
    var maxNormal = c.b3Vec3_zero;
    var maxSeparation = -flt_max;
    var maxIndex1: c_int = c.B3_NULL_INDEX;
    var maxIndex2: c_int = c.B3_NULL_INDEX;
    const squaredTolerance: f32 = 0.005 * 0.005;

    var edgeIndex: c_int = 2;
    const a = c.b3Dot(capsuleEdge, plane.normal);
    var v1 = vertices[2];
    for (vertices[0..3], 0..) |v2, index| {
        const triangleEdge = c.b3Sub(v2, v1);
        const sideNormal = c.b3Normalize(c.b3Cross(triangleEdge, plane.normal));

        // Pretend the triangle edge embeds a zero area face with a side normal. This
        // provides a way to find an edge-edge normal that points outward from
        // the triangle.
        const b = c.b3Dot(capsuleEdge, sideNormal);

        // Is the capsule edge parallel to the triangle edge? If so, face contact can handle it.
        if (a * a + b * b < squaredTolerance * c.b3LengthSquared(capsuleEdge)) {
            v1 = v2;
            edgeIndex = @intCast(index);
            continue;
        }

        // Similar to hull vs hull (b3QueryEdgeDirections)
        var axis = if (a * b <= 0.0)
            c.b3Lerp(sideNormal, plane.normal, b / (b - a))
        else
            c.b3Lerp(sideNormal, c.b3Neg(plane.normal), b / (a + b));

        if (validation) base.assert(c.b3LengthSquared(axis) > 1000.0 * flt_min);
        axis = c.b3Normalize(axis);
        const separation = c.b3Dot(axis, c.b3Sub(p1, v1));

        if (separation > maxSeparation) {
            // Note: We don't exit early if we find a separating axis here since we want to
            // find the best one for caching and account for the convex radius later.
            maxNormal = axis;
            maxSeparation = separation;
            maxIndex1 = edgeIndex;
            maxIndex2 = 0;
        }

        v1 = v2;
        edgeIndex = @intCast(index);
    }

    // Save result
    return .{ .normal = maxNormal, .separation = maxSeparation, .indexA = maxIndex1, .indexB = maxIndex2 };
}

/// The capsule segment as the two clip vertices the face clip starts from.
fn capsuleSegment(capsule: *const c.b3Capsule) [2]ClipVertex {
    return .{
        .{ .position = capsule.center1, .separation = 0.0, .pair = c.b3MakeFeaturePair(c.b3_featureShapeA, 0, c.b3_featureShapeA, 0) },
        .{ .position = capsule.center2, .separation = 0.0, .pair = c.b3MakeFeaturePair(c.b3_featureShapeA, 1, c.b3_featureShapeA, 1) },
    };
}

pub export fn b3BuildTriangleAndCapsuleFaceContact(manifold: *Manifold, triangle: [*]const Vec3, plane: Plane, capsule: *const c.b3Capsule) void {
    base.assert(manifold.pointCount == 0);

    var segment = capsuleSegment(capsule);

    const havePoints = clipSegmentToTriangleFace(&segment, triangle, plane);
    if (!havePoints) {
        return;
    }

    const radius = capsule.radius;
    const distance1 = c.b3PlaneSeparation(plane, segment[0].position);
    const distance2 = c.b3PlaneSeparation(plane, segment[1].position);

    const speculative = speculativeDistance();
    if (distance1 > speculative + radius and distance2 > speculative + radius) {
        return;
    }

    // Average points. Half-way between capsule bottom and triangle plane.
    const point1 = c.b3MulSub(segment[0].position, 0.5 * (distance1 + capsule.radius), plane.normal);
    const point2 = c.b3MulSub(segment[1].position, 0.5 * (distance2 + capsule.radius), plane.normal);

    manifold.normal = plane.normal;
    manifold.feature = c.b3_featureTriangleFace;
    manifold.pointCount = 2;

    var pt = &manifold.points[0];
    pt.point = point1;
    pt.separation = distance1 - capsule.radius;
    pt.pair = segment[0].pair;

    pt = &manifold.points[1];
    pt.point = point2;
    pt.separation = distance2 - capsule.radius;
    pt.pair = segment[1].pair;
}

fn buildTriangleAndCapsuleEdgeContact(manifold: *Manifold, triangle: [*]const Vec3, plane: Plane, capsule: *const c.b3Capsule, query: SeparatingAxis) void {
    base.assert(0 <= query.indexA and query.indexA < 3);

    const p1 = capsule.center1;
    const p2 = capsule.center2;
    const capsuleEdge = c.b3Sub(p2, p1);

    const indexA: usize = @intCast(query.indexA);
    const v1 = triangle[indexA];
    const v2 = triangle[(indexA + 1) % 3];
    const triangleEdge = c.b3Sub(v2, v1);

    const sideNormal = c.b3Normalize(c.b3Cross(triangleEdge, plane.normal));

    // Pretend the triangle edge embeds a zero area face with a side normal. This
    // provides a way to find an edge-edge normal that points outward from
    // the triangle.
    const a = c.b3Dot(capsuleEdge, plane.normal);
    const b = c.b3Dot(capsuleEdge, sideNormal);

    // Is the capsule edge parallel to the triangle edge? If so, face contact can handle it.
    const squaredTolerance: f32 = 0.005 * 0.005;
    if (a * a + b * b < squaredTolerance * c.b3LengthSquared(capsuleEdge)) {
        return;
    }

    // Similar to hull vs hull (b3QueryEdgeDirections)
    const normal = query.normal;
    const result = c.b3LineDistance(v1, triangleEdge, p1, capsuleEdge);

    if (result.fraction1 < 0.0 or 1.0 < result.fraction1 or result.fraction2 < 0.0 or 1.0 < result.fraction2) {
        // closest point beyond end points
        return;
    }

    const point = c.b3Lerp(result.point1, c.b3MulSub(result.point2, capsule.radius, normal), 0.5);
    const separation = c.b3Dot(normal, c.b3Sub(p1, v1));

    manifold.normal = normal;
    manifold.pointCount = 1;
    manifold.feature = edge_features[indexA];

    const pt = &manifold.points[0];
    pt.point = point;
    pt.separation = separation - capsule.radius;
    pt.pair = c.b3MakeFeaturePair(c.b3_featureShapeA, query.indexA, c.b3_featureShapeB, query.indexB);
}

pub export fn b3CollideTriangleAndCapsule(manifold: *Manifold, capacity: c_int, triangleA: [*]const Vec3, capsuleB: *const c.b3Capsule, cache: *c.b3SimplexCache) void {
    manifold.pointCount = 0;

    if (capacity < 2) {
        return;
    }

    const v1 = triangleA[0];
    const v2 = triangleA[1];
    const v3 = triangleA[2];
    const plane = c.b3MakePlaneFromPoints(v1, v2, v3);
    const capsuleCenter = c.b3Lerp(capsuleB.center1, capsuleB.center2, 0.5);

    const offset = c.b3PlaneSeparation(plane, capsuleCenter);
    if (offset < 0.0) {
        // Cull back side collision
        return;
    }

    const distanceInput: c.b3DistanceInput = .{
        .proxyA = .{ .points = triangleA, .count = 3, .radius = 0.0 },
        .proxyB = .{ .points = &capsuleB.center1, .count = 2, .radius = 0.0 },
        .transform = c.b3Transform_identity,
        .useRadii = false,
    };

    const distanceOutput = c.b3ShapeDistance(&distanceInput, cache, null, 0);
    const radius = capsuleB.radius;
    if (distanceOutput.distance > radius + speculativeDistance()) {
        // Shapes are separated, persist the cache
        return;
    }

    if (distanceOutput.distance > 100.0 * flt_epsilon) {
        // Shallow penetration
        const delta = c.b3Normalize(c.b3Sub(distanceOutput.pointB, distanceOutput.pointA));

        // Try to create two contact points if closest points difference is nearly parallel to face normal
        const kTolerance: f32 = 0.2;
        const cosAngle = c.b3AbsFloat(c.b3Dot(plane.normal, delta));
        if (cosAngle > kTolerance) {
            // Clip capsule segment against side planes of reference face
            var segment = capsuleSegment(capsuleB);

            const havePoints = clipSegmentToTriangleFace(&segment, triangleA, plane);

            if (havePoints) {
                const distance1 = c.b3PlaneSeparation(plane, segment[0].position);
                const distance2 = c.b3PlaneSeparation(plane, segment[1].position);

                const normal = plane.normal;
                const point1 = c.b3MulSub(segment[0].position, 0.5 * (radius + distance1), normal);
                const point2 = c.b3MulSub(segment[1].position, 0.5 * (radius + distance2), normal);

                // Normal points from triangle to capsule
                manifold.normal = normal;
                manifold.feature = c.b3_featureTriangleFace;
                manifold.pointCount = 2;

                var mp = &manifold.points[0];
                mp.point = point1;
                mp.separation = distance1 - radius;
                mp.pair = segment[0].pair;

                mp = &manifold.points[1];
                mp.point = point2;
                mp.separation = distance2 - radius;
                mp.pair = segment[1].pair;

                return;
            }
        }

        // Create contact from closest points.
        const point = c.b3Lerp(distanceOutput.pointA, c.b3MulSub(distanceOutput.pointB, radius, delta), 0.5);

        // Normal points from triangle to capsule.
        manifold.normal = delta;
        manifold.pointCount = 1;
        manifold.feature = getTriangleFeature(cache);

        const mp = &manifold.points[0];
        mp.point = point;
        mp.separation = distanceOutput.distance - radius;
        mp.pair = c.b3FeaturePair_single;

        return;
    }

    // Deep penetration

    const faceQuery = queryTriangleFaceAndCapsule(plane, capsuleB);
    if (faceQuery.separation > radius) {
        // Shapes are separated. Should be impossible for a reasonable capsule radius.
        return;
    }

    const edgeQuery = queryTriangleAndCapsuleEdges(triangleA, plane, capsuleB);
    if (edgeQuery.separation > radius) {
        // Shapes are separated. Should be impossible for a reasonable capsule radius.
        return;
    }

    // Create face contact
    var faceSeparation = faceQuery.separation - radius;
    b3BuildTriangleAndCapsuleFaceContact(manifold, triangleA, plane, capsuleB);
    if (validation) base.assert(manifold.pointCount == 0 or manifold.pointCount == 2);
    if (manifold.pointCount == 2) {
        // This becomes the clipped separation.
        faceSeparation = c.b3MinFloat(manifold.points[0].separation, manifold.points[1].separation);
    }

    if (edgeQuery.indexA == c.B3_NULL_INDEX) {
        // No valid edge contact.
        return;
    }

    // Face contact can be empty if it does not realize the axis of minimum penetration.
    // Create edge contact if face contact fails or edge contact is significantly better!
    const edgeSeparation = edgeQuery.separation - radius;
    if (manifold.pointCount == 0 or edgeSeparation > faceSeparation + linearSlop()) {
        // Edge contact
        buildTriangleAndCapsuleEdgeContact(manifold, triangleA, plane, capsuleB, edgeQuery);
    }
}

fn getTriangleSupport(points: *const [3]Vec3, direction: Vec3) c_int {
    var index: c_int = 0;
    var distance = c.b3Dot(points[0], direction);

    var d = c.b3Dot(points[1], direction);
    if (d > distance) {
        distance = d;
        index = 1;
    }

    d = c.b3Dot(points[2], direction);
    if (d > distance) {
        return 2;
    }

    return index;
}

fn queryTriangleFace(triangle: *const TriangleData, hull: *const Hull) SeparatingAxis {
    const hullPoints = c.b3GetHullPoints(hull);
    const plane = triangle.plane;
    const normal = c.b3Neg(plane.normal);
    const vertexIndex = c.b3FindHullSupportVertex(hull, normal);
    const support = hullPoints[@intCast(vertexIndex)];
    const separation = c.b3PlaneSeparation(plane, support);

    return .{
        .normal = plane.normal,
        .separation = separation,
        .indexA = 0,
        .indexB = vertexIndex,
        .type = c.b3_faceAxisA,
    };
}

fn queryHullFace(triangle: *const TriangleData, hull: *const Hull) SeparatingAxis {
    const hullPlanes = c.b3GetHullPlanes(hull);
    const faceCount: usize = @intCast(hull.faceCount);

    const trianglePoints = [3]Vec3{ triangle.v1, triangle.v2, triangle.v3 };

    var maxNormal = c.b3Vec3_zero;
    var maxFaceSeparation = -infinity;
    var maxFaceIndex: c_int = c.B3_NULL_INDEX;
    var maxVertexIndex: c_int = c.B3_NULL_INDEX;

    for (hullPlanes[0..faceCount], 0..) |plane, faceIndex| {
        const vertexIndex = getTriangleSupport(&trianglePoints, c.b3Neg(plane.normal));
        const support = trianglePoints[@intCast(vertexIndex)];
        const separation = c.b3PlaneSeparation(plane, support);
        if (separation > maxFaceSeparation) {
            maxNormal = plane.normal;
            maxFaceSeparation = separation;
            maxFaceIndex = @intCast(faceIndex);
            maxVertexIndex = vertexIndex;
        }
    }

    // Normal points from triangle to hull
    return .{
        .normal = c.b3Neg(maxNormal),
        .separation = maxFaceSeparation,
        .indexA = maxVertexIndex,
        .indexB = maxFaceIndex,
        .type = c.b3_faceAxisB,
    };
}

// A: hull, B: triangle
fn queryTriangleAndHullEdges(triangle: *const TriangleData, hull: *const Hull) SeparatingAxis {
    var result: SeparatingAxis = .{
        .normal = c.b3Vec3_zero,
        .separation = -infinity,
        .indexA = c.B3_NULL_INDEX,
        .indexB = c.B3_NULL_INDEX,
        .type = c.b3_edgePairAxis,
    };

    const trianglePoints = [3]Vec3{ triangle.v1, triangle.v2, triangle.v3 };
    const triangleEdges = [3]Vec3{ triangle.e1, triangle.e2, triangle.e3 };
    const triNormal = triangle.plane.normal;

    const hullEdges = c.b3GetHullEdges(hull);
    const hullPoints = c.b3GetHullPoints(hull);
    const hullPlanes = c.b3GetHullPlanes(hull);
    const edgeCount = hull.edgeCount;
    const squaredTolerance: f32 = 0.005 * 0.005;

    var i: c_int = 0;
    while (i < edgeCount) : (i += 2) {
        const edge = &hullEdges[@intCast(i)];
        const twin = &hullEdges[@intCast(i + 1)];
        base.assert(edge.twin == i + 1 and twin.twin == i);

        const hullPoint = hullPoints[edge.origin];
        const hullEdge = c.b3Sub(hullPoints[twin.origin], hullPoint);

        const hullNormal1 = hullPlanes[edge.face].normal;
        const hullNormal2 = hullPlanes[twin.face].normal;

        for (triangleEdges, 0..) |triEdge, j| {
            const cab = c.b3Dot(hullNormal1, triEdge);
            const dab = c.b3Dot(hullNormal2, triEdge);
            const bcd = c.b3Dot(triNormal, hullEdge);
            if (cab * dab >= 0.0 or cab * bcd <= 0.0) {
                continue;
            }

            // Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
            if (c.b3MaxFloat(cab * cab, dab * dab) < squaredTolerance * c.b3LengthSquared(triEdge)) {
                continue;
            }

            // Similar to hull vs hull (b3QueryEdgeDirections)
            // dot(hullNormal1 + t * (hullNormal2 - hullNormal1), triEdge) = 0
            // Normal points out of hull by construction.
            const t = cab / (cab - dab);
            var axis = c.b3Lerp(hullNormal1, hullNormal2, t);
            if (validation) base.assert(c.b3LengthSquared(axis) > 1000.0 * flt_min);
            axis = c.b3Normalize(axis);
            const separation = c.b3Dot(axis, c.b3Sub(trianglePoints[j], hullPoint));

            if (separation > result.separation) {
                // Note: We don't exit early if we find a separating axis here since we want to
                // find the best one for caching.
                // Flip normal to point from triangle to hull.
                result.normal = c.b3Neg(axis);
                result.separation = separation;
                result.indexA = @intCast(j);
                result.indexB = i;
            }
        }
    }

    return result;
}

/// Writes the clipped points that pass the speculative filter and returns their count.
/// `onReference` moves each point onto the reference plane (the hull face case).
fn writeClipPoints(manifold: *Manifold, clipPoints: []const ClipVertex, refNormal: Vec3, minSeparation: *f32, enableSpeculative: bool, comptime onReference: bool) c_int {
    var finalPointCount: usize = 0;
    for (clipPoints) |*clipPoint| {
        minSeparation.* = c.b3MinFloat(minSeparation.*, clipPoint.separation);

        if (!enableSpeculative and clipPoint.separation > meshRestOffset()) {
            continue;
        }

        const pt = &manifold.points[finalPointCount];
        if (onReference) {
            // Move point onto hull face improved culling
            pt.point = c.b3MulSub(clipPoint.position, clipPoint.separation, refNormal);
            pt.separation = clipPoint.separation;
            pt.pair = c.b3FlipPair(clipPoint.pair);
        } else {
            // Move point onto triangle surface for improved culling
            // b3Vec3 point = b3MulSub( clipPoint->position, clipPoint->separation, refPlane.normal );
            pt.point = clipPoint.position;
            pt.separation = clipPoint.separation;
            pt.pair = clipPoint.pair;
        }

        finalPointCount += 1;
    }
    return @intCast(finalPointCount);
}

fn collideHullFace(manifold: *Manifold, pointCapacity: c_int, triangle: *const TriangleData, hull: *const Hull, query: SeparatingAxis, cache: *SATCache, enableSpeculative: bool) f32 {
    if (validation) {
        base.assert(query.type == c.b3_faceAxisB);
        base.assert(0 <= query.indexA and query.indexA < 3);
        base.assert(0 <= query.indexB and query.indexB < hull.faceCount);
    }

    manifold.pointCount = 0;

    const hullFaces = c.b3GetHullFaces(hull);
    const hullEdges = c.b3GetHullEdges(hull);
    const hullPlanes = c.b3GetHullPlanes(hull);
    const hullPoints = c.b3GetHullPoints(hull);

    // Reference hull face
    const refPlane = hullPlanes[@intCast(query.indexB)];

    // Build clip polygon from triangle face (the incident face)
    var buffer1 = uninit([max_clip_points]ClipVertex);
    var buffer2 = uninit([max_clip_points]ClipVertex);

    const v1 = triangle.v1;
    const v2 = triangle.v2;
    const v3 = triangle.v3;
    buffer1[0] = .{ .position = v1, .separation = c.b3PlaneSeparation(refPlane, v1), .pair = c.b3MakeFeaturePair(c.b3_featureShapeB, 2, c.b3_featureShapeB, 0) };
    buffer1[1] = .{ .position = v2, .separation = c.b3PlaneSeparation(refPlane, v2), .pair = c.b3MakeFeaturePair(c.b3_featureShapeB, 0, c.b3_featureShapeB, 1) };
    buffer1[2] = .{ .position = v3, .separation = c.b3PlaneSeparation(refPlane, v3), .pair = c.b3MakeFeaturePair(c.b3_featureShapeB, 1, c.b3_featureShapeB, 2) };
    var pointCount: c_int = 3;

    // Clip triangle face against side planes of reference face
    var input: [*]ClipVertex = &buffer1;
    var output: [*]ClipVertex = &buffer2;

    const face = &hullFaces[@intCast(query.indexB)];
    var edgeIndex: c_int = face.edge;

    while (true) {
        const edge = &hullEdges[@intCast(edgeIndex)];
        const nextEdgeIndex: c_int = edge.next;
        const next = &hullEdges[@intCast(nextEdgeIndex)];
        const vertex1 = hullPoints[edge.origin];
        const vertex2 = hullPoints[next.origin];
        const tangent = c.b3Normalize(c.b3Sub(vertex2, vertex1));
        const binormal = c.b3Cross(tangent, refPlane.normal);

        const clipPlane = c.b3MakePlaneFromNormalAndPoint(binormal, vertex1);

        pointCount = c.b3ClipPolygon(output, input, pointCount, clipPlane, edgeIndex, refPlane);
        base.assert(pointCount <= max_clip_points);

        if (pointCount < 3) {
            // Using a stale cache
            cache.* = .{};
            return query.separation;
        }

        // Swap buffers, output becomes input for the next clipping plane
        std.mem.swap([*]ClipVertex, &output, &input);
        edgeIndex = nextEdgeIndex;
        if (edgeIndex == face.edge) break;
    }

    pointCount = c.b3MinInt(pointCount, pointCapacity);
    var minSeparation = flt_max;
    const finalPointCount = writeClipPoints(manifold, input[0..@intCast(pointCount)], refPlane.normal, &minSeparation, enableSpeculative, true);

    const speculative = if (enableSpeculative) speculativeDistance() else meshRestOffset();
    if (minSeparation > speculative) {
        // This can occur with a stale SAT cache
        manifold.pointCount = 0;
        cache.* = .{};
        return minSeparation;
    }

    manifold.pointCount = finalPointCount;
    manifold.normal = c.b3Neg(refPlane.normal);
    manifold.feature = c.b3_featureHullFace;

    // Save cache
    cache.separation = minSeparation;
    cache.type = c.b3_faceAxisB;
    cache.indexA = @intCast(query.indexA);
    cache.indexB = @intCast(query.indexB);
    return minSeparation;
}

fn collideTriangleFace(manifold: *Manifold, pointCapacity: c_int, triangle: *const TriangleData, hull: *const Hull, query: SeparatingAxis, cache: *SATCache, enableSpeculative: bool) f32 {
    if (validation) {
        base.assert(query.type == c.b3_faceAxisA);
        base.assert(query.indexA == 0);
        base.assert(0 <= query.indexB and query.indexB < hull.vertexCount);
        base.assert(manifold.pointCount == 0);
    }

    const hullFaces = c.b3GetHullFaces(hull);
    const hullEdges = c.b3GetHullEdges(hull);
    const hullPoints = c.b3GetHullPoints(hull);

    // Find incident face
    const refPlane = triangle.plane;

    const incFace = c.b3FindIncidentFace(hull, refPlane.normal, query.indexB);

    // Build clip polygon from incident face
    var buffer1 = uninit([2 * max_clip_points]ClipVertex);
    var buffer2 = uninit([2 * max_clip_points]ClipVertex);
    var pointCount: c_int = 0;
    const face = &hullFaces[@intCast(incFace)];
    var hullEdgeIndex: c_int = face.edge;

    while (true) {
        const edge = &hullEdges[@intCast(hullEdgeIndex)];

        const nextEdgeIndex: c_int = edge.next;
        const next = &hullEdges[@intCast(nextEdgeIndex)];

        const hullPoint = hullPoints[next.origin];
        buffer1[@intCast(pointCount)] = .{
            .position = hullPoint,
            .separation = c.b3PlaneSeparation(refPlane, hullPoint),
            .pair = c.b3MakeFeaturePair(c.b3_featureShapeB, hullEdgeIndex, c.b3_featureShapeB, nextEdgeIndex),
        };

        pointCount += 1;
        hullEdgeIndex = nextEdgeIndex;
        if (hullEdgeIndex == face.edge or pointCount >= 2 * max_clip_points) break;
    }

    base.assert(pointCount >= 3);

    // Clip incident face against side planes of reference face (triangle)
    var input: [*]ClipVertex = &buffer1;
    var output: [*]ClipVertex = &buffer2;

    const trianglePoints = [3]Vec3{ triangle.v1, triangle.v2, triangle.v3 };
    const triangleEdges = [3]Vec3{ triangle.e1, triangle.e2, triangle.e3 };

    var i: c_int = 0;
    while (i < 3 and pointCount > 0) : (i += 1) {
        var sideNormal = c.b3Cross(triangleEdges[@intCast(i)], refPlane.normal);
        sideNormal = c.b3Normalize(sideNormal);

        const clipPlane = c.b3MakePlaneFromNormalAndPoint(sideNormal, trianglePoints[@intCast(i)]);

        pointCount = c.b3ClipPolygon(output, input, pointCount, clipPlane, i, refPlane);
        base.assert(pointCount <= 2 * max_clip_points);

        std.mem.swap([*]ClipVertex, &output, &input);
    }

    if (pointCount == 0) {
        // Triangle face clipped away. Invalidate cache.
        cache.* = .{};
        return flt_max;
    }

    pointCount = c.b3MinInt(pointCount, pointCapacity);

    var minSeparation = flt_max;
    const finalPointCount = writeClipPoints(manifold, input[0..@intCast(pointCount)], refPlane.normal, &minSeparation, enableSpeculative, false);

    const speculative = if (enableSpeculative) speculativeDistance() else meshRestOffset();
    if (minSeparation >= speculative) {
        // This can happens if the objects move a part while re-using a cached axis
        cache.* = .{};
        return minSeparation;
    }

    manifold.pointCount = finalPointCount;
    manifold.normal = refPlane.normal;
    manifold.feature = c.b3_featureTriangleFace;

    // Save cache
    cache.separation = minSeparation;
    cache.type = c.b3_faceAxisA;
    cache.indexA = @intCast(query.indexA);
    cache.indexB = @intCast(query.indexB);
    return minSeparation;
}

fn collideTriangleAndHullEdges(manifold: *Manifold, capacity: c_int, trianglePoint: Vec3, triangleEdge: Vec3, hull: *const Hull, query: SeparatingAxis, cache: *SATCache) void {
    if (validation) {
        base.assert(query.type == c.b3_edgePairAxis);
        base.assert(0 <= query.indexA and query.indexA < 3);
        base.assert(0 <= query.indexB and query.indexB < hull.edgeCount);
        base.assert(query.separation <= 2.0 * speculativeDistance());
    }

    const pA = trianglePoint;
    const eA = triangleEdge;

    const edgesB = c.b3GetHullEdges(hull);
    const pointsB = c.b3GetHullPoints(hull);
    const edgeB = &edgesB[@intCast(query.indexB)];
    const twinB = &edgesB[edgeB.twin];
    const pB = pointsB[edgeB.origin];
    const qB = pointsB[twinB.origin];
    const eB = c.b3Sub(qB, pB);

    // Get the closest points between the infinite edge lines
    const result = c.b3LineDistance(pA, eA, pB, eB);

    // Is one of the closest points outside of the associated edge segment?
    if (capacity == 0 or result.fraction1 < 0.0 or 1.0 < result.fraction1 or result.fraction2 < 0.0 or
        1.0 < result.fraction2)
    {
        // Invalid edge pair, no points generated
        base.assert(manifold.pointCount == 0);
        cache.* = .{};
        return;
    }

    const separation = c.b3Dot(query.normal, c.b3Sub(pB, pA));
    const point = c.b3MulSV(0.5, c.b3Add(result.point1, result.point2));

    const pt = &manifold.points[0];
    pt.point = point;
    pt.separation = separation;
    pt.pair = c.b3MakeFeaturePair(c.b3_featureShapeA, query.indexA, c.b3_featureShapeB, query.indexB);

    // Save cache
    cache.separation = separation;
    cache.type = c.b3_edgePairAxis;
    cache.indexA = @intCast(query.indexA);
    cache.indexB = @intCast(query.indexB);

    manifold.normal = query.normal;
    manifold.pointCount = 1;
    manifold.feature = edge_features[@intCast(query.indexA)];
}

fn makeTriangleData(v1: Vec3, v2: Vec3, v3: Vec3, plane: Plane) TriangleData {
    return .{
        .v1 = v1,
        .v2 = v2,
        .v3 = v3,
        .e1 = c.b3Sub(v2, v1),
        .e2 = c.b3Sub(v3, v2),
        .e3 = c.b3Sub(v1, v3),
        .plane = plane,
    };
}

// Triangle face contact wrapper.
pub export fn b3BuildTriangleAndHullFaceContact(manifold: *Manifold, capacity: c_int, triangle: [*]const Vec3, hull: *const Hull, cache: *SATCache, enableSpeculative: bool) void {
    manifold.pointCount = 0;

    const triangleData = makeTriangleData(triangle[0], triangle[1], triangle[2], c.b3MakePlaneFromPoints(triangle[0], triangle[1], triangle[2]));

    const query = queryTriangleFace(&triangleData, hull);
    var faceCache: SATCache = .{};
    _ = collideTriangleFace(manifold, capacity, &triangleData, hull, query, &faceCache, enableSpeculative);

    if (manifold.pointCount > 0) {
        cache.* = faceCache;
    }
}

export var b3_triangleConvexCalls: c.b3AtomicInt = .{};
export var b3_triangleCacheHits: c.b3AtomicInt = .{};

/// The cached axis, re-tested. Returns true when it settled the pair (separated, or contact
/// points rebuilt); false after invalidating the cache for a full SAT search.
fn useCache(manifold: *Manifold, capacity: c_int, triangle: *const TriangleData, trianglePoints: *const [3]Vec3, triangleEdges: *const [3]Vec3, hullB: *const Hull, cache: *SATCache, enableSpeculative: bool, speculative: f32, slop: f32) bool {
    const trianglePlane = triangle.plane;
    const edges = c.b3GetHullEdges(hullB);
    const hullPlanes = c.b3GetHullPlanes(hullB);
    const hullPoints = c.b3GetHullPoints(hullB);

    switch (cache.type) {
        c.b3_faceAxisA => {
            base.assert(cache.indexA == 0);

            const vertexIndex = c.b3FindHullSupportVertex(hullB, c.b3Neg(trianglePlane.normal));
            const support = hullPoints[@intCast(vertexIndex)];
            const separation = c.b3PlaneSeparation(trianglePlane, support);
            if (separation > speculative) {
                // Cache hit, shapes are separated
                return true;
            }

            const faceQuery: SeparatingAxis = .{
                .normal = trianglePlane.normal,
                .separation = separation,
                .indexA = cache.indexA,
                .indexB = vertexIndex,
                .type = c.b3_faceAxisA,
            };

            // Read cache but don't modify it
            var localCache = cache.*;
            const clippedSeparation = collideTriangleFace(manifold, capacity, triangle, hullB, faceQuery, &localCache, enableSpeculative);

            if (manifold.pointCount > 0 and c.b3AbsFloat(cache.separation - clippedSeparation) < slop) {
                // Cache hit, contact points generated
                return true;
            }

            // Invalidate cache and fall through
            manifold.pointCount = 0;
            cache.* = .{};
        },

        c.b3_faceAxisB => {
            base.assert(cache.indexB < hullB.faceCount);

            const plane = hullPlanes[cache.indexB];

            // Get triangle support point
            var vertexIndex: usize = 0;
            var distance = -c.b3Dot(trianglePoints[0], plane.normal);
            for (trianglePoints[1..3], 1..) |point, i| {
                const d = -c.b3Dot(point, plane.normal);
                if (d > distance) {
                    distance = d;
                    vertexIndex = i;
                }
            }

            const support = trianglePoints[vertexIndex];

            // Separation of triangle support point with hull plane
            const separation = c.b3PlaneSeparation(plane, support);
            if (separation > speculative) {
                // Cache hit, shapes are separated
                return true;
            }

            // Note: it is possible for a hull face to lean into an edge direction while mainting
            // a valid cache. But this has never been observed.

            // Deep overlap may lead to an invalid cache
            // todo confirm
            const isDeep = separation < -2.0 * slop;

            // Don't persist deep cache or allow separation to change too much
            if (!isDeep) {
                //  Try to rebuild contact from last features
                const faceQuery: SeparatingAxis = .{
                    .normal = c.b3Neg(plane.normal),
                    .separation = separation,
                    .indexA = @intCast(vertexIndex),
                    .indexB = cache.indexB,
                    .type = c.b3_faceAxisB,
                };

                // Read cache but don't modify it
                var localCache = cache.*;
                const clippedSeparation = collideHullFace(manifold, capacity, triangle, hullB, faceQuery, &localCache, enableSpeculative);

                // Cache reuse is only successful if it creates contact points and the clipped separation didn't change much.
                if (manifold.pointCount > 0 and c.b3AbsFloat(cache.separation - clippedSeparation) < slop) {
                    // Cache hit, contact points generated
                    return true;
                }
            }

            // Invalidate cache and fall through
            manifold.pointCount = 0;
            cache.* = .{};
        },

        c.b3_edgePairAxis => {
            base.assert(cache.indexA < 3);
            const indexA = cache.indexA;

            const triPoint = trianglePoints[indexA];
            const triEdge = triangleEdges[indexA];

            base.assert(cache.indexB < hullB.edgeCount - 1);
            const indexB: c_int = cache.indexB;

            const edge2 = &edges[@intCast(indexB)];
            const twin2 = &edges[@intCast(indexB + 1)];
            base.assert(edge2.twin == indexB + 1 and twin2.twin == indexB);

            const hullPoint = hullPoints[edge2.origin];
            const hullEdge = c.b3Sub(hullPoints[twin2.origin], hullPoint);
            const hullNormal1 = hullPlanes[edge2.face].normal;
            const hullNormal2 = hullPlanes[twin2.face].normal;

            // Confirm the edge pair is still a Minkowski face.
            // See "Collision Detection of Convex Polyhedra Based on Duality Transformation"
            // Simplified for triangle versus hull.
            const cab = c.b3Dot(hullNormal1, triEdge);
            const dab = c.b3Dot(hullNormal2, triEdge);
            const bcd = c.b3Dot(trianglePlane.normal, hullEdge);

            if (cab * dab < 0.0 and cab * bcd > 0.0) {
                const squaredTolerance: f32 = 0.005 * 0.005;

                // Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
                if (c.b3MaxFloat(cab * cab, dab * dab) >= squaredTolerance * c.b3LengthSquared(triEdge)) {
                    // Similar to hull vs hull (b3QueryEdgeDirections)
                    // dot(hullNormal1 + t * (hullNormal2 - hullNormal1), triEdge) = 0
                    // Normal points out of hull by construction.
                    const t = cab / (cab - dab);
                    var axis = c.b3Lerp(hullNormal1, hullNormal2, t);
                    if (validation) base.assert(c.b3LengthSquared(axis) > 1000.0 * flt_min);
                    axis = c.b3Normalize(axis);
                    const separation = c.b3Dot(axis, c.b3Sub(triPoint, hullPoint));
                    if (separation > speculative) {
                        // Cache hit, shapes are separated
                        return true;
                    }

                    if (c.b3AbsFloat(cache.separation - separation) < slop) {
                        // Try to rebuild contact from last features
                        // Flip normal to point from triangle to hull
                        const edgeQuery: SeparatingAxis = .{
                            .normal = c.b3Neg(axis),
                            .indexA = indexA,
                            .indexB = indexB,
                            .separation = separation,
                            .type = c.b3_edgePairAxis,
                        };

                        // Read cache but don't modify it
                        var localCache = cache.*;
                        collideTriangleAndHullEdges(manifold, capacity, triPoint, triEdge, hullB, edgeQuery, &localCache);

                        if (manifold.pointCount > 0) {
                            // Cache hit, contact point generated
                            return true;
                        }
                    }
                }
            }

            // Invalidate cache and fall through
            cache.* = .{};
        },

        // This case is for testing
        c.b3_manualFaceAxisA => {
            const query = queryTriangleFace(triangle, hullB);
            _ = collideTriangleFace(manifold, capacity, triangle, hullB, query, cache, enableSpeculative);
            return true;
        },

        // This case is for testing
        c.b3_manualFaceAxisB => {
            const query = queryHullFace(triangle, hullB);
            _ = collideHullFace(manifold, capacity, triangle, hullB, query, cache, enableSpeculative);
            return true;
        },

        // This case is for testing
        c.b3_manualEdgePairAxis => {
            const query = queryTriangleAndHullEdges(triangle, hullB);
            if (query.indexA != c.B3_NULL_INDEX) {
                const trianglePoint = trianglePoints[@intCast(query.indexA)];
                const triangleEdge = triangleEdges[@intCast(query.indexA)];
                collideTriangleAndHullEdges(manifold, capacity, trianglePoint, triangleEdge, hullB, query, cache);
            }
            return true;
        },

        else => base.assert(cache.type == c.b3_invalidAxis),
    }
    return false;
}

// Triangle is in the local space of the hull for efficiency.
pub export fn b3CollideTriangleAndHull(manifold: *Manifold, capacity: c_int, v1: Vec3, v2: Vec3, v3: Vec3, hullB: *const Hull, cache: *SATCache, enableSpeculative: bool) void {
    manifold.pointCount = 0;
    manifold.feature = c.b3_featureNone;

    if (capacity < 4) {
        return;
    }

    const trianglePlane = c.b3MakePlaneFromPoints(v1, v2, v3);
    const slop = linearSlop();

    const offset = c.b3PlaneSeparation(trianglePlane, hullB.center);
    if (cache.type == c.b3_backsideAxis) {
        // Use hysteresis to avoid jitter on wavy meshes
        if (c.b3AbsFloat(cache.separation - offset) < slop) {
            return;
        }

        cache.type = c.b3_invalidAxis;
    }

    if (offset < -slop) {
        // Cull back side collision. Cache offset to add hysteresis.
        cache.type = c.b3_backsideAxis;
        cache.separation = offset;
        return;
    }

    const trianglePoints = [3]Vec3{ v1, v2, v3 };
    const triangle = makeTriangleData(v1, v2, v3, trianglePlane);
    const triangleEdges = [3]Vec3{ triangle.e1, triangle.e2, triangle.e3 };

    const hullPoints = c.b3GetHullPoints(hullB);

    const speculative = if (enableSpeculative) speculativeDistance() else meshRestOffset();
    cache.hit = 1;

    // Attempt to use the cache to speed up collision
    if (useCache(manifold, capacity, &triangle, &trianglePoints, &triangleEdges, hullB, cache, enableSpeculative, speculative, slop)) {
        return;
    }

    // Cache miss
    cache.hit = 0;

    // Find axis of minimum penetration
    const faceQueryA = queryTriangleFace(&triangle, hullB);
    if (faceQueryA.separation > speculative) {
        // Separating axis found
        cache.separation = faceQueryA.separation;
        cache.type = c.b3_faceAxisA;
        cache.indexA = @intCast(faceQueryA.indexA);
        cache.indexB = @intCast(faceQueryA.indexB);
        return;
    }

    const faceQueryB = queryHullFace(&triangle, hullB);
    if (faceQueryB.separation > speculative) {
        // Separating axis found
        cache.separation = faceQueryB.separation;
        cache.type = c.b3_faceAxisB;
        cache.indexA = @intCast(faceQueryB.indexA);
        cache.indexB = @intCast(faceQueryB.indexB);
        return;
    }

    const edgeQuery = queryTriangleAndHullEdges(&triangle, hullB);
    if (edgeQuery.separation > speculative) {
        // Separating axis found
        cache.separation = edgeQuery.separation;
        cache.type = c.b3_edgePairAxis;
        cache.indexA = @intCast(edgeQuery.indexA);
        cache.indexB = @intCast(edgeQuery.indexB);
        return;
    }

    // Don't admit a hull face significantly opposed to the triangle face.
    // Need a tolerance to avoid ghost collisions.
    const pushingDown = c.b3Dot(faceQueryB.normal, trianglePlane.normal) < -0.25;
    const clipSeparation = if (faceQueryB.separation >= faceQueryA.separation and !pushingDown)
        collideHullFace(manifold, capacity, &triangle, hullB, faceQueryB, cache, enableSpeculative)
    else
        collideTriangleFace(manifold, capacity, &triangle, hullB, faceQueryA, cache, enableSpeculative);

    // Does an edge axis exist?
    if (edgeQuery.indexA != c.B3_NULL_INDEX) {
        // When axes are aligned the edge separation can be garbage.
        // If a face axis has positive separation there may be no points.
        const maxFaceSeparation = c.b3MaxFloat(faceQueryA.separation, faceQueryB.separation);

        // The edge axis can win if the hull face axis is significantly aligned with the edge axis.
        var crossesEdge = false;
        if (manifold.pointCount >= 1 and manifold.feature == c.b3_featureHullFace and edgeQuery.separation > clipSeparation) {
            const edgeAxis = c.b3Normalize(triangleEdges[@intCast(edgeQuery.indexA)]);

            // Is the angle less than ~84 degrees?
            crossesEdge = c.b3AbsFloat(c.b3Dot(faceQueryB.normal, edgeAxis)) > crossing_tolerance;
        }

        if ((manifold.pointCount == 0 and edgeQuery.separation > maxFaceSeparation) or
            (manifold.pointCount == 1 and edgeQuery.separation > clipSeparation + slop) or crossesEdge)
        {
            base.assert(0 <= edgeQuery.indexA and edgeQuery.indexA < 3);
            const trianglePoint = trianglePoints[@intCast(edgeQuery.indexA)];
            const triangleEdge = triangleEdges[@intCast(edgeQuery.indexA)];
            manifold.pointCount = 0;
            collideTriangleAndHullEdges(manifold, capacity, trianglePoint, triangleEdge, hullB, edgeQuery, cache);

            if (crossesEdge and manifold.pointCount == 0) {
                _ = collideHullFace(manifold, capacity, &triangle, hullB, faceQueryB, cache, enableSpeculative);
            }
        }
    }

    // Using the speculative distance means that sometimes there are no valid contact points from SAT.
    // In this fall back to GJK. This is important to prevent tunneling in rare cases.
    if (manifold.pointCount == 0) {
        const triangleB = [3]Vec3{ v1, v2, v3 };
        const input: c.b3DistanceInput = .{
            .proxyA = .{ .points = &triangleB, .count = 3, .radius = 0.0 },
            .proxyB = .{ .points = hullPoints, .count = hullB.vertexCount, .radius = 0.0 },
            .transform = c.b3Transform_identity,
            .useRadii = false,
        };

        var simplexCache: c.b3SimplexCache = .{};
        const output = c.b3ShapeDistance(&input, &simplexCache, null, 0);

        if (0.0 < output.distance and output.distance <= speculative) {
            base.assert(0 < simplexCache.count and simplexCache.count <= 3);

            manifold.pointCount = 1;
            manifold.feature = getTriangleFeature(&simplexCache);
            manifold.normal = output.normal;
            manifold.points[0].point = output.pointB;
            manifold.points[0].separation = output.distance;

            // This feature pair not accurate but maybe it doesn't matter
            manifold.points[0].pair = c.b3FeaturePair_single;
        }

        // No way to cache this scenario
        cache.* = .{};
    }
}
