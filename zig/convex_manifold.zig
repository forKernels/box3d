//! Port of src/convex_manifold.c: contact manifolds between spheres, capsules and
//! hulls. The hull SAT itself is wide (b3ComputeSeparatingAxisW4/W8, zig/wide.zig);
//! this file picks the width and builds the face and edge contacts.
const std = @import("std");
const base = @import("base.zig");
const has_width_8 = @import("simd.zig").has_width_8;
const c = base.c;

const Vec3 = c.b3Vec3;
const Plane = c.b3Plane;
const Transform = c.b3Transform;
const ClipVertex = c.b3ClipVertex;
const HullData = c.b3HullData;
const LocalManifold = c.b3LocalManifold;
const LocalManifoldPoint = c.b3LocalManifoldPoint;
const SeparatingAxis = c.b3SeparatingAxis;
const SATCache = c.b3SATCache;

const flt_max = std.math.floatMax(f32);
const flt_min = std.math.floatMin(f32);
const flt_epsilon = std.math.floatEps(f32);
const max_clip_points: c_int = c.B3_MAX_CLIP_POINTS;

const feature_shape_a: c.b3FeatureOwner = c.b3_featureShapeA;
const feature_shape_b: c.b3FeatureOwner = c.b3_featureShapeB;

// b3SeparatingFeature as stored in b3SeparatingAxis, and as the uint8_t of b3SATCache.
const face_axis_a: c.b3SeparatingFeature = c.b3_faceAxisA;
const face_axis_b: c.b3SeparatingFeature = c.b3_faceAxisB;
const edge_pair_axis: c.b3SeparatingFeature = c.b3_edgePairAxis;
const invalid_axis: c.b3SeparatingFeature = c.b3_invalidAxis;

comptime {
    // Only the 4-point reduction is ported; the general one needs algorithm.h's b3Hull2D.
    if (c.B3_MAX_MANIFOLD_POINTS != 4) @compileError("convex_manifold.zig ports the B3_MAX_MANIFOLD_POINTS == 4 reduction only");
}

// The length-unit constants of constants.h; B3_LINEAR_SLOP calls
// b3GetLengthUnitsPerMeter(), so translate-c cannot fold them.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

fn speculativeDistance() f32 {
    return 4.0 * linearSlop();
}

fn len(count: c_int) usize {
    return @intCast(count);
}

/// The C's (uint8_t) cast of an int index.
fn toU8(value: c_int) u8 {
    return @truncate(@as(c_uint, @bitCast(value)));
}

fn clipSegment(segment: *[2]ClipVertex, plane: Plane) c_int {
    var vertexCount: usize = 0;
    const vertex1 = segment[0];
    const vertex2 = segment[1];

    const distance1 = c.b3PlaneSeparation(plane, vertex1.position);
    const distance2 = c.b3PlaneSeparation(plane, vertex2.position);

    // If the points are behind the plane
    if (distance1 <= 0.0) {
        segment[vertexCount] = vertex1;
        vertexCount += 1;
    }
    if (distance2 <= 0.0) {
        segment[vertexCount] = vertex2;
        vertexCount += 1;
    }

    // If the points are on different sides of the plane
    if (distance1 * distance2 < 0.0) {
        // Find intersection point of edge and plane
        const t = distance1 / (distance1 - distance2);
        segment[vertexCount].position = c.b3Add(c.b3MulSV(1.0 - t, vertex1.position), c.b3MulSV(t, vertex2.position));
        segment[vertexCount].pair = if (distance1 > 0.0) vertex1.pair else vertex2.pair;
        vertexCount += 1;
    }

    return @intCast(vertexCount);
}

fn clipSegmentToHullFace(segment: *[2]ClipVertex, hull: *const HullData, refFace: c_int) c_int {
    const faces = c.b3GetHullFaces(hull);
    const planes = c.b3GetHullPlanes(hull);
    const edges = c.b3GetHullEdges(hull);
    const points = c.b3GetHullPoints(hull);

    const refPlane = planes[len(refFace)];

    const face = &faces[len(refFace)];

    var edgeIndex: u8 = face.edge;
    while (true) {
        const edge = &edges[edgeIndex];
        const nextEdgeIndex = edge.next;
        const next = &edges[nextEdgeIndex];

        const vertex1 = points[edge.origin];
        const vertex2 = points[next.origin];
        const tangent = c.b3Normalize(c.b3Sub(vertex2, vertex1));
        const binormal = c.b3Cross(tangent, refPlane.normal);

        const pointCount = clipSegment(segment, c.b3MakePlaneFromNormalAndPoint(binormal, vertex1));
        if (pointCount < 2) return 0;

        edgeIndex = nextEdgeIndex;
        if (edgeIndex == face.edge) break;
    }

    return 2;
}

fn queryFaceDirectionHullAndCapsule(hull: *const HullData, capsule: *const c.b3Capsule, capsuleTransform: Transform) SeparatingAxis {
    var maxFaceIndex: c_int = -1;
    var maxVertexIndex: c_int = -1;
    var maxFaceSeparation = -flt_max;
    const planes = c.b3GetHullPlanes(hull);

    const capsulePoints = [2]Vec3{
        c.b3TransformPoint(capsuleTransform, capsule.center1),
        c.b3TransformPoint(capsuleTransform, capsule.center2),
    };

    for (0..len(hull.faceCount)) |faceIndex| {
        const plane = planes[faceIndex];

        const vertexIndex = c.b3GetPointSupport(&capsulePoints, 2, c.b3Neg(plane.normal));
        const support = capsulePoints[len(vertexIndex)];
        const separation = c.b3PlaneSeparation(plane, support);
        if (separation > maxFaceSeparation) {
            maxVertexIndex = vertexIndex;
            maxFaceIndex = @intCast(faceIndex);
            maxFaceSeparation = separation;
        }
    }

    return .{
        .normal = planes[len(maxFaceIndex)].normal,
        .separation = maxFaceSeparation,
        .indexA = toU8(maxFaceIndex),
        .indexB = toU8(maxVertexIndex),
    };
}

fn queryEdgeDirectionHullAndCapsule(hull: *const HullData, capsule: *const c.b3Capsule, capsuleTransform: Transform) SeparatingAxis {
    // Find axis of minimum penetration
    var maxNormal = c.b3Vec3_zero;
    var maxSeparation = -flt_max;
    var maxIndexA: c_int = c.B3_NULL_INDEX;
    var maxIndexB: c_int = c.B3_NULL_INDEX;

    // We perform all computations in local space of the hull
    const pA = c.b3TransformPoint(capsuleTransform, capsule.center1);
    const qA = c.b3TransformPoint(capsuleTransform, capsule.center2);
    const eA = c.b3Sub(qA, pA);

    const edges = c.b3GetHullEdges(hull);
    const points = c.b3GetHullPoints(hull);
    const planes = c.b3GetHullPlanes(hull);
    const squaredTolerance = c.B3_PARALLEL_EDGE_TOL * c.B3_PARALLEL_EDGE_TOL;

    var index: usize = 0;
    while (index < len(hull.edgeCount)) : (index += 2) {
        const edge = &edges[index];
        const twin = &edges[index + 1];
        base.assert(edge.twin == index + 1 and twin.twin == index);

        const qB = points[twin.origin];
        const uB = planes[edge.face].normal;
        const vB = planes[twin.face].normal;

        // An isolated edge (e.g. like in a capsule) defines a circle through the
        // origin on the Gauss map. So testing for overlap between this circle and
        // the arc AB simplifies to a plane test.
        const cba = c.b3Dot(uB, eA);
        const dba = c.b3Dot(vB, eA);

        if (cba * dba < 0.0) {
            // Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
            if (c.b3MaxFloat(cba * cba, dba * dba) < squaredTolerance * c.b3LengthSquared(eA)) continue;

            // The intersection of the arcs on the Gauss map is the edge pair axis. Cast the
            // arc of hull B (from uB to vB) against the plane containing the arc of hull A:
            // dot(uB + t * (vB - uB), eA) == 0
            // then
            // t = cba / (cba - dba)
            //
            // The signs of cba and dba differ (Minkowski test), so the division is safe.
            //
            // The axis generated points from B to A by construction since it lands between
            // two face normals on B. This removes the need to orient the separation axis
            // using the hull centers.
            //
            // The axis is perpendicular to both edges so I can use qA and qB as arbitrary
            // points on edgeA and edgeB to measure the separation.

            const t = cba / (cba - dba);
            var axis = c.b3Lerp(uB, vB, t);
            axis = c.b3Normalize(axis);
            const separation = c.b3Dot(axis, c.b3Sub(qA, qB));

            if (separation > maxSeparation) {
                // Note: We don't exit early if we find a separating axis here since we want to
                // find the best one for caching and account for the convex radius later.
                maxNormal = axis;
                maxSeparation = separation;
                maxIndexA = 0;
                maxIndexB = @intCast(index);
            }
        }
    }

    // Save result
    return .{
        .normal = maxNormal,
        .separation = maxSeparation,
        .indexA = maxIndexA,
        .indexB = maxIndexB,
    };
}

pub export fn b3CollideSpheres(manifold: *LocalManifold, capacity: c_int, sphereA: *const c.b3Sphere, sphereB: *const c.b3Sphere, transformBtoA: Transform) void {
    if (capacity == 0) return;

    // Work in shapeB coordinates
    const center1 = sphereA.center;
    const center2 = c.b3TransformPoint(transformBtoA, sphereB.center);

    const totalRadius = sphereA.radius + sphereB.radius;
    const maxDistance = totalRadius + speculativeDistance();
    const offset = c.b3Sub(center2, center1);
    const distanceSq = c.b3LengthSquared(offset);

    if (distanceSq > maxDistance * maxDistance) {
        // We found a separating axis
        return;
    }

    var normal: Vec3 = .{ .x = 0.0, .y = 1.0, .z = 0.0 };
    const distance = @sqrt(distanceSq);
    if (distance * distance > 1000.0 * flt_min) {
        normal = c.b3MulSV(1.0 / distance, offset);
    }

    // Contact at the midpoint
    // 0.5 * ( ((c1 + rA*n) + c2) - rB*n )
    const point = c.b3MulSV(0.5, c.b3MulSub(c.b3Add(c.b3MulAdd(center1, sphereA.radius, normal), center2), sphereB.radius, normal));

    // Manifold in frame B
    manifold.normal = normal;
    manifold.pointCount = 1;

    const pt = &manifold.points[0];
    pt.point = point;
    pt.separation = distance - totalRadius;
    pt.pair = c.b3FeaturePair_single;
}

pub export fn b3CollideCapsuleAndSphere(manifold: *LocalManifold, capacity: c_int, capsuleA: *const c.b3Capsule, sphereB: *const c.b3Sphere, transformBtoA: Transform) void {
    manifold.pointCount = 0;

    if (capacity < 1) return;

    // Work in shape B coordinates
    const center = c.b3TransformPoint(transformBtoA, sphereB.center);
    const center1 = capsuleA.center1;
    const center2 = capsuleA.center2;

    const totalRadius = sphereB.radius + capsuleA.radius;
    const maxDistance = totalRadius + speculativeDistance();

    const closestPoint = c.b3PointToSegmentDistance(center1, center2, center);
    const offset = c.b3Sub(center, closestPoint);
    const distanceSq = c.b3LengthSquared(offset);

    if (distanceSq > maxDistance * maxDistance) {
        // We found a separating axis
        return;
    }

    var normal: Vec3 = .{ .x = 0.0, .y = 1.0, .z = 0.0 };
    const distance = @sqrt(distanceSq);
    if (distance * distance > 1000.0 * flt_min) {
        normal = c.b3MulSV(1.0 / distance, offset);
    }

    // Contact at the midpoint
    // 0.5 * (((center - sB*n) + closestPoint) + cA*n)
    const point = c.b3MulSV(0.5, c.b3MulAdd(c.b3Add(c.b3MulSub(center, sphereB.radius, normal), closestPoint), capsuleA.radius, normal));

    // Manifold in frame B
    manifold.normal = normal;
    manifold.pointCount = 1;

    const pt = &manifold.points[0];
    pt.point = point;
    pt.separation = distance - totalRadius;
    pt.pair = c.b3FeaturePair_single;
}

pub export fn b3CollideHullAndSphere(manifold: *LocalManifold, capacity: c_int, hullA: *const HullData, sphereB: *const c.b3Sphere, transformBtoA: Transform, cache: *c.b3SimplexCache) void {
    manifold.pointCount = 0;

    if (capacity == 0) return;

    const center = c.b3TransformPoint(transformBtoA, sphereB.center);

    const speculative = speculativeDistance();

    // Work in shapeA coordinates

    var distanceInput: c.b3DistanceInput = undefined;
    distanceInput.proxyA = .{ .points = c.b3GetHullPoints(hullA), .count = hullA.vertexCount, .radius = 0.0 };
    distanceInput.proxyB = .{ .points = &center, .count = 1, .radius = 0.0 };
    distanceInput.transform = c.b3Transform_identity;
    distanceInput.useRadii = false;

    const radiusA: f32 = 0.0;
    const radiusB = sphereB.radius;
    const radius = radiusA + radiusB;

    const distanceOutput = c.b3ShapeDistance(&distanceInput, cache, null, 0);

    if (distanceOutput.distance > radius + speculative) {
        // We found a separating axis
        cache.* = .{};
        return;
    }

    if (distanceOutput.distance > 100.0 * flt_epsilon) {
        // Shallow penetration
        const normal = c.b3Normalize(c.b3Sub(distanceOutput.pointB, distanceOutput.pointA));

        // cA is the projection of the sphere center onto to the hull (pointA if radiusA == 0).
        const cA = c.b3MulAdd(center, radiusA - c.b3Dot(c.b3Sub(center, distanceOutput.pointA), normal), normal);

        // cB is the deepest point on the sphere with respect to the reference f
        const cB = c.b3MulSub(center, radiusB, normal);

        const point = c.b3Lerp(cA, cB, 0.5);

        // Manifold in frame A
        manifold.normal = normal;
        manifold.pointCount = 1;

        const pt = &manifold.points[0];
        pt.point = point;
        pt.separation = distanceOutput.distance - radius;
        pt.pair = c.b3FeaturePair_single;
    } else {
        // Deep penetration
        var bestIndex: c_int = -1;
        var bestDistance = -flt_max;
        const planes = c.b3GetHullPlanes(hullA);

        for (0..len(hullA.faceCount)) |index| {
            const plane = planes[index];

            const distance = c.b3PlaneSeparation(plane, center);
            if (distance > bestDistance) {
                bestIndex = @intCast(index);
                bestDistance = distance;
            }
        }
        base.assert(bestIndex >= 0);

        const normal = planes[len(bestIndex)].normal;

        // cA is the projection of the sphere center onto to the hull
        const cA = c.b3MulAdd(center, radiusA - c.b3Dot(c.b3Sub(center, distanceOutput.pointA), normal), normal);

        // cB is the deepest point on the sphere with respect to the reference f
        const cB = c.b3MulSub(center, radiusB, normal);

        const point = c.b3Lerp(cA, cB, 0.5);

        // Manifold in frame A
        manifold.normal = normal;
        manifold.pointCount = 1;

        const pt = &manifold.points[0];
        pt.point = point;
        pt.separation = bestDistance - radius;
        pt.pair = c.b3FeaturePair_single;
    }
}

/// The two end points of a capsule segment as clip vertices.
fn segmentVertices(position1: Vec3, position2: Vec3) [2]ClipVertex {
    return .{
        .{ .position = position1, .separation = 0.0, .pair = c.b3MakeFeaturePair(feature_shape_a, 0, feature_shape_a, 0) },
        .{ .position = position2, .separation = 0.0, .pair = c.b3MakeFeaturePair(feature_shape_a, 1, feature_shape_a, 1) },
    };
}

pub export fn b3CollideCapsules(manifold: *LocalManifold, capacity: c_int, capsuleA: *const c.b3Capsule, capsuleB: *const c.b3Capsule, transformBtoA: Transform) void {
    manifold.pointCount = 0;

    if (capacity < 2) return;

    // Work in shapeA coordinates
    const centerA1 = capsuleA.center1;
    const centerA2 = capsuleA.center2;
    const centerB1 = c.b3TransformPoint(transformBtoA, capsuleB.center1);
    const centerB2 = c.b3TransformPoint(transformBtoA, capsuleB.center2);

    const radius = capsuleA.radius + capsuleB.radius;
    const maxDistance = radius + speculativeDistance();

    const result = c.b3SegmentDistance(centerA1, centerA2, centerB1, centerB2);
    const offset = c.b3Sub(result.point2, result.point1);
    const distanceSquared = c.b3LengthSquared(offset);
    const minDistance = 0.01 * linearSlop();

    if (distanceSquared > maxDistance * maxDistance or distanceSquared < minDistance * minDistance) {
        // We found a separating axis
        return;
    }

    var lengthA: f32 = undefined;
    const segmentA = c.b3Sub(centerA2, centerA1);
    const edgeA = c.b3GetLengthAndNormalize(&lengthA, segmentA);
    if (lengthA < linearSlop()) return; // B3_MIN_CAPSULE_LENGTH

    var lengthB: f32 = undefined;
    const segmentB = c.b3Sub(centerB2, centerB1);
    const edgeB = c.b3GetLengthAndNormalize(&lengthB, segmentB);
    if (lengthB < linearSlop()) return;

    // Parallel edges: |eA x eB| = sin(alpha)
    const alphaTol: f32 = 0.05;
    const alphaTolSqr = alphaTol * alphaTol;
    const axis = c.b3Cross(edgeA, edgeB);

    // Try to create two contact points if the capsules are nearly parallel
    if (c.b3LengthSquared(axis) < alphaTolSqr) {
        // Clip segment B against side planes of segment A

        // Sides planes of A
        const planesA = [2]Plane{
            .{ .normal = c.b3Neg(edgeA), .offset = -c.b3Dot(edgeA, capsuleA.center1) },
            .{ .normal = edgeA, .offset = c.b3Dot(edgeA, capsuleA.center2) },
        };

        // Clip points for B
        var verticesB = segmentVertices(centerB1, centerB2);

        var pointCount = clipSegment(&verticesB, planesA[0]);
        if (pointCount == 2) {
            pointCount = clipSegment(&verticesB, planesA[1]);
        }

        if (pointCount == 2) {
            // Closest points on A to the clipped points on B.
            const closestPoint1 = c.b3PointToSegmentDistance(centerA1, centerA2, verticesB[0].position);
            const closestPoint2 = c.b3PointToSegmentDistance(centerA1, centerA2, verticesB[1].position);

            const distance1 = c.b3Distance(closestPoint1, verticesB[0].position);
            const distance2 = c.b3Distance(closestPoint2, verticesB[1].position);
            if (distance1 <= radius and distance2 <= radius) {
                if (distance1 < minDistance or distance2 < minDistance) {
                    // Avoid divide by zero
                    return;
                }

                const normal1 = c.b3MulSV(1.0 / distance1, c.b3Sub(verticesB[0].position, closestPoint1));
                const normal2 = c.b3MulSV(1.0 / distance2, c.b3Sub(verticesB[1].position, closestPoint2));
                const normal = c.b3Normalize(c.b3Add(normal1, normal2));
                const radiusA = capsuleA.radius;
                const radiusB = capsuleB.radius;

                // Contact is at the midpoint: 0.5 * (((vB.pos + rA*nK) + cP) - rB*n)
                const point1 = c.b3MulSV(0.5, c.b3MulSub(c.b3Add(c.b3MulAdd(verticesB[0].position, radiusA, normal1), closestPoint1), radiusB, normal));
                const point2 = c.b3MulSV(0.5, c.b3MulSub(c.b3Add(c.b3MulAdd(verticesB[1].position, radiusA, normal2), closestPoint2), radiusB, normal));

                // Manifold in frame A
                manifold.normal = normal;
                manifold.pointCount = 2;

                const pt1 = &manifold.points[0];
                pt1.point = point1;
                pt1.separation = distance1 - radius;
                pt1.pair = verticesB[0].pair;

                const pt2 = &manifold.points[1];
                pt2.point = point2;
                pt2.separation = distance2 - radius;
                pt2.pair = verticesB[1].pair;

                return;
            }
        }
    }

    var distance: f32 = undefined;
    const normal = c.b3GetLengthAndNormalize(&distance, offset);
    // Contact at the midpoint 0.5 * (((p1 + rA*n) + p2) - rB*n)
    const point = c.b3MulSV(0.5, c.b3MulSub(c.b3Add(c.b3MulAdd(result.point1, capsuleA.radius, normal), result.point2), capsuleB.radius, normal));

    // Manifold in frame A
    manifold.normal = normal;
    manifold.pointCount = 1;

    const pt = &manifold.points[0];
    pt.point = point;
    pt.separation = distance - radius;
    pt.pair = c.b3FeaturePair_single;
}

fn buildHullFaceAndCapsuleContact(manifold: *LocalManifold, hullA: *const HullData, capsuleB: *const c.b3Capsule, transformBtoA: Transform, query: SeparatingAxis) bool {
    // Work in shapeA coordinates
    const planes = c.b3GetHullPlanes(hullA);

    // Clip the capsule edge against the side planes of the reference face
    const refFace = query.indexA;
    const refPlane = planes[len(refFace)];

    var segmentB = segmentVertices(c.b3TransformPoint(transformBtoA, capsuleB.center1), c.b3TransformPoint(transformBtoA, capsuleB.center2));

    const pointCount = clipSegmentToHullFace(&segmentB, hullA, refFace);
    if (pointCount < 2) return false;

    const distance1 = c.b3PlaneSeparation(refPlane, segmentB[0].position);
    const distance2 = c.b3PlaneSeparation(refPlane, segmentB[1].position);
    const speculative = speculativeDistance();

    if (distance1 <= speculative or distance2 <= speculative) {
        const normal = refPlane.normal;
        const point1 = c.b3MulSub(segmentB[0].position, 0.5 * (distance1 + capsuleB.radius), normal);
        const point2 = c.b3MulSub(segmentB[1].position, 0.5 * (distance2 + capsuleB.radius), normal);

        // Manifold in frame A
        manifold.normal = normal;
        manifold.pointCount = 2;

        const pt1 = &manifold.points[0];
        pt1.point = point1;
        pt1.separation = distance1 - capsuleB.radius;
        pt1.pair = segmentB[0].pair;

        const pt2 = &manifold.points[1];
        pt2.point = point2;
        pt2.separation = distance2 - capsuleB.radius;
        pt2.pair = segmentB[1].pair;

        return true;
    }

    return false;
}

fn buildHullAndCapsuleEdgeContact(manifold: *LocalManifold, capacity: c_int, hullA: *const HullData, capsuleB: *const c.b3Capsule, transformBtoA: Transform, query: SeparatingAxis) bool {
    if (capacity < 1) return false;

    // Work in shapeA coordinates

    const pc = c.b3TransformPoint(transformBtoA, capsuleB.center1);
    const qc = c.b3TransformPoint(transformBtoA, capsuleB.center2);
    const ec = c.b3Sub(qc, pc);

    const edges = c.b3GetHullEdges(hullA);
    const points = c.b3GetHullPoints(hullA);

    const edge2 = &edges[len(query.indexB)];
    const twin2 = &edges[edge2.twin];
    const ph = points[edge2.origin];
    const qh = points[twin2.origin];
    const eh = c.b3Sub(qh, ph);

    const normal = query.normal;

    var result = c.b3LineDistance(ph, eh, pc, ec);

    if (c.b3IsWithinSegments(&result) == false) {
        // closest point beyond end points
        return false;
    }

    const point = c.b3MulSV(0.5, c.b3Add(c.b3MulSub(result.point1, capsuleB.radius, normal), result.point2));
    const separation = c.b3Dot(normal, c.b3Sub(result.point2, result.point1));

    // Manifold in frame A
    manifold.normal = normal;
    manifold.pointCount = 1;

    const pt = &manifold.points[0];
    pt.point = point;
    pt.separation = separation - capsuleB.radius;
    pt.pair = c.b3MakeFeaturePair(feature_shape_a, query.indexA, feature_shape_b, query.indexB);
    return true;
}

pub export fn b3CollideHullAndCapsule(manifold: *LocalManifold, capacity: c_int, hullA: *const HullData, capsuleB: *const c.b3Capsule, transformBtoA: Transform, cache: *c.b3SimplexCache) void {
    manifold.pointCount = 0;

    if (capacity < 2) return;

    // Work in shapeA coordinates
    var distanceInput: c.b3DistanceInput = undefined;
    distanceInput.proxyA = .{ .points = c.b3GetHullPoints(hullA), .count = hullA.vertexCount, .radius = 0.0 };
    // center1 and center2 are adjacent: a two point proxy.
    distanceInput.proxyB = .{ .points = &capsuleB.center1, .count = 2, .radius = 0.0 };
    distanceInput.transform = transformBtoA;
    distanceInput.useRadii = false;

    const distanceOutput = c.b3ShapeDistance(&distanceInput, cache, null, 0);
    const speculative = speculativeDistance();

    if (distanceOutput.distance > capsuleB.radius + speculative) {
        // We found a separating axis
        cache.* = .{};
        return;
    }

    if (distanceOutput.distance > 100.0 * flt_epsilon) {
        const planes = c.b3GetHullPlanes(hullA);

        // Shallow penetration
        const delta = distanceOutput.normal;
        const refFace = c.b3FindHullSupportFace(hullA, delta);
        const refPlane = planes[len(refFace)];

        // Try to create two contact points if closest
        // points difference is nearly parallel to face normal
        const kTolerance: f32 = 0.998;
        if (c.b3AbsFloat(c.b3Dot(refPlane.normal, delta)) > kTolerance) {
            // Clip capsule segment against side planes of reference face
            var verticesB = segmentVertices(c.b3TransformPoint(transformBtoA, capsuleB.center1), c.b3TransformPoint(transformBtoA, capsuleB.center2));

            const pointCount = clipSegmentToHullFace(&verticesB, hullA, refFace);

            if (pointCount == 2) {
                const distance1 = c.b3PlaneSeparation(refPlane, verticesB[0].position);
                const distance2 = c.b3PlaneSeparation(refPlane, verticesB[1].position);
                if (distance1 <= capsuleB.radius + speculative or distance2 <= capsuleB.radius + speculative) {
                    const normal = refPlane.normal;
                    const point1 = c.b3MulSub(verticesB[0].position, 0.5 * (capsuleB.radius + distance1), normal);
                    const point2 = c.b3MulSub(verticesB[1].position, 0.5 * (capsuleB.radius + distance2), normal);

                    // Manifold in frame A
                    manifold.normal = normal;
                    manifold.pointCount = 2;

                    const pt1 = &manifold.points[0];
                    pt1.point = point1;
                    pt1.separation = distance1 - capsuleB.radius;
                    pt1.pair = verticesB[0].pair;

                    const pt2 = &manifold.points[1];
                    pt2.point = point2;
                    pt2.separation = distance2 - capsuleB.radius;
                    pt2.pair = verticesB[1].pair;

                    return;
                }
            }
        }

        // Create contact from closest points
        const point = c.b3MulSV(0.5, c.b3Add(c.b3MulSub(distanceOutput.pointA, capsuleB.radius, delta), distanceOutput.pointB));

        // Manifold in frame A
        manifold.normal = delta;
        manifold.pointCount = 1;

        const pt = &manifold.points[0];
        pt.point = point;
        pt.separation = distanceOutput.distance - capsuleB.radius;
        pt.pair = c.b3FeaturePair_single;
        return;
    }

    // Deep penetration

    const faceQuery = queryFaceDirectionHullAndCapsule(hullA, capsuleB, transformBtoA);
    if (faceQuery.separation > capsuleB.radius) {
        // We found a separating axis
        return;
    }

    const edgeQuery = queryEdgeDirectionHullAndCapsule(hullA, capsuleB, transformBtoA);
    if (edgeQuery.separation > capsuleB.radius) {
        // We found a separating axis
        return;
    }

    // Create face contact
    var faceSeparation = faceQuery.separation - capsuleB.radius;
    _ = buildHullFaceAndCapsuleContact(manifold, hullA, capsuleB, transformBtoA, faceQuery);
    if (manifold.pointCount == 2) {
        // This becomes the clipped separation.
        faceSeparation = c.b3MinFloat(manifold.points[0].separation, manifold.points[1].separation);
    }

    // Is there a valid edge-edge axis?
    if (edgeQuery.indexA == c.B3_NULL_INDEX) return;

    // Face contact can be empty if it does not realize the axis of minimum penetration.
    // Create edge contact if face contact fails or edge contact is significantly better!
    const edgeSeparation = edgeQuery.separation - capsuleB.radius;
    if (manifold.pointCount == 0 or edgeSeparation > faceSeparation + linearSlop()) {
        // Edge contact
        _ = buildHullAndCapsuleEdgeContact(manifold, capacity, hullA, capsuleB, transformBtoA, edgeQuery);
    }
}

// Reduce the manifold points to a maximum of 4 points.
// Note: this modifies the input point array to improve performance
fn reduceManifoldPoints(manifold: *LocalManifold, capacity: c_int, points: []LocalManifoldPoint) void {
    if (capacity < 4) return;

    var count = points.len;
    if (count <= 4) {
        for (points, 0..) |point, i| manifold.points[i] = point;
        manifold.pointCount = @intCast(count);
        return;
    }

    const normal = manifold.normal;
    const speculative = speculativeDistance();
    const tolSqr = speculative * speculative;

    // This bias is very important for contact point consistency across time steps.
    // It creates a pecking order to avoid flickering between candidates with similar scores.
    const bias: f32 = 0.95;

    // Step 1: find extreme point that is touching
    var bestIndex: ?usize = null;
    var bestScore = -flt_max;

    // Arbitrary tangent direction
    const searchDirection = c.b3ArbitraryPerp(normal);
    for (points[0..count], 0..) |*pt, index| {
        if (pt.separation > speculative) continue;

        // The deeper the better
        const score = -pt.separation + c.b3Dot(searchDirection, pt.point);
        if (bias * score > bestScore) {
            bestIndex = index;
            bestScore = score;
        }
    }

    const best1 = bestIndex orelse {
        manifold.pointCount = 0;
        return;
    };

    manifold.points[0] = points[best1];
    manifold.pointCount = 1;

    // Remove best point from array
    points[best1] = points[count - 1];
    count -= 1;

    const a = manifold.points[0].point;

    // Step 2: Find farthest point in 2D
    bestScore = 0.0;
    bestIndex = null;

    for (points[0..count], 0..) |*pt, index| {
        const d = c.b3Sub(pt.point, a);
        const v = c.b3MulSub(d, c.b3Dot(d, normal), normal);
        const distanceSquared = c.b3LengthSquared(v);
        const separation = c.b3MaxFloat(0.0, -pt.separation);
        const score = distanceSquared + 4.0 * separation * separation;
        if (bias * score > bestScore) {
            bestScore = score;
            bestIndex = index;
        }
    }

    if (bestScore < tolSqr) return;

    // bestScore >= tolSqr > 0 was set by some point.
    const best2 = bestIndex.?;
    manifold.points[1] = points[best2];
    manifold.pointCount = 2;

    // Remove best point from array
    points[best2] = points[count - 1];
    count -= 1;

    const b = manifold.points[1].point;

    // Step 3: Find the point with the maximum triangular area
    bestScore = tolSqr;
    bestIndex = null;
    var bestSignedArea: f32 = 0.0;
    const ba = c.b3Sub(b, a);
    for (points[0..count], 0..) |*pt, index| {
        const signedArea = c.b3Dot(normal, c.b3Cross(ba, c.b3Sub(pt.point, a)));
        const score = c.b3AbsFloat(signedArea);
        if (bias * score >= bestScore) {
            bestScore = score;
            bestIndex = index;
            bestSignedArea = signedArea;
        }
    }

    const best3 = bestIndex orelse return;

    manifold.points[2] = points[best3];
    manifold.pointCount = 3;
    points[best3] = points[count - 1];
    count -= 1;

    const cpt = manifold.points[2].point;

    // Step 4: get the point that adds the most area outside the current triangle
    bestScore = tolSqr;
    bestIndex = null;
    const sign: f32 = if (bestSignedArea < 0.0) -1.0 else 1.0;
    for (points[0..count], 0..) |*pt, index| {
        const p = pt.point;
        const u_1 = sign * c.b3Dot(normal, c.b3Cross(c.b3Sub(p, a), ba));
        const u_2 = sign * c.b3Dot(normal, c.b3Cross(c.b3Sub(p, b), c.b3Sub(cpt, b)));
        const u_3 = sign * c.b3Dot(normal, c.b3Cross(c.b3Sub(p, cpt), c.b3Sub(a, cpt)));
        const score = c.b3MaxFloat(u_1, c.b3MaxFloat(u_2, u_3));

        if (bias * score > bestScore) {
            bestScore = score;
            bestIndex = index;
        }
    }

    if (bestIndex) |best4| {
        manifold.points[len(manifold.pointCount)] = points[best4];
        manifold.pointCount += 1;
    }
}

fn buildPolygon(out: []ClipVertex, transform: Transform, hull: *const HullData, incFace: c_int, refPlane: Plane) c_int {
    const faces = c.b3GetHullFaces(hull);
    const edges = c.b3GetHullEdges(hull);
    const points = c.b3GetHullPoints(hull);

    const face = &faces[len(incFace)];
    var edgeIndex: u8 = face.edge;
    base.assert(edges[edgeIndex].face == incFace);

    var outCount: usize = 0;

    const matrix = c.b3MakeMatrixFromQuat(transform.q);

    while (true) {
        const edge = &edges[edgeIndex];

        const nextEdgeIndex = edge.next;
        const next = &edges[nextEdgeIndex];

        const position = c.b3Add(c.b3MulMV(matrix, points[next.origin]), transform.p);
        out[outCount] = .{
            .position = position,
            .separation = c.b3PlaneSeparation(refPlane, position),
            .pair = c.b3MakeFeaturePair(feature_shape_b, edgeIndex, feature_shape_b, nextEdgeIndex),
        };
        outCount += 1;

        edgeIndex = nextEdgeIndex;
        if (edgeIndex == face.edge or outCount >= out.len) break;
    }

    return @intCast(outCount);
}

fn buildFaceAContact(manifold: *LocalManifold, capacity: c_int, hullA: *const HullData, hullB: *const HullData, transformBtoA: Transform, query: SeparatingAxis, cache: *SATCache) bool {
    base.assert(capacity > 0);

    const facesA = c.b3GetHullFaces(hullA);
    const edgesA = c.b3GetHullEdges(hullA);
    const planesA = c.b3GetHullPlanes(hullA);
    const pointsA = c.b3GetHullPoints(hullA);

    // Reference face
    const refFace = query.indexA;
    const refPlane = planesA[len(refFace)];

    // Find incident face
    const refNormalInB = c.b3InvRotateVector(transformBtoA.q, refPlane.normal);
    const incFace = c.b3FindIncidentFace(hullB, refNormalInB, query.indexB);

    // Build clip polygon from incident face in frame A
    var buffer1: [len(max_clip_points)]ClipVertex = undefined;
    var buffer2: [len(max_clip_points)]ClipVertex = undefined;
    var pointCount = buildPolygon(&buffer1, transformBtoA, hullB, incFace, refPlane);

    // Clip incident face against side planes of reference face
    var input: [*]ClipVertex = &buffer1;
    var output: [*]ClipVertex = &buffer2;

    const face = &facesA[len(refFace)];
    var edgeIndex: u8 = face.edge;

    while (true) {
        const edge = &edgesA[edgeIndex];
        const nextEdgeIndex = edge.next;
        const next = &edgesA[nextEdgeIndex];
        const vertex1 = pointsA[edge.origin];
        const vertex2 = pointsA[next.origin];
        const tangent = c.b3Normalize(c.b3Sub(vertex2, vertex1));
        const binormal = c.b3Cross(tangent, refPlane.normal);

        const clipPlane = c.b3MakePlaneFromNormalAndPoint(binormal, vertex1);

        pointCount = c.b3ClipPolygon(output, input, pointCount, clipPlane, edgeIndex, refPlane);
        base.assert(pointCount <= max_clip_points);

        std.mem.swap([*]ClipVertex, &output, &input);

        if (pointCount < 3) {
            cache.* = .{};
            return false;
        }

        edgeIndex = nextEdgeIndex;
        if (edgeIndex == face.edge) break;
    }

    pointCount = c.b3MinInt(pointCount, max_clip_points);

    var points: [len(max_clip_points)]LocalManifoldPoint = undefined;
    var minSeparation = flt_max;

    manifold.normal = refPlane.normal;

    for (input[0..len(pointCount)], points[0..len(pointCount)]) |*clipPoint, *pt| {
        // Using the half-way point keeps the points in the same position when swapping reference face from A to B.
        const point = c.b3MulSub(clipPoint.position, 0.5 * clipPoint.separation, refPlane.normal);

        // Old way of pushing onto the reference face.
        // b3Vec3 point = clipPoint->position - clipPoint->separation * refPlane.normal;

        pt.* = .{
            .point = point,
            .separation = clipPoint.separation,
            .pair = clipPoint.pair,
        };

        minSeparation = c.b3MinFloat(minSeparation, clipPoint.separation);
    }

    if (minSeparation >= speculativeDistance()) {
        cache.* = .{};
        return false;
    }

    reduceManifoldPoints(manifold, capacity, points[0..len(pointCount)]);

    // Save cache
    cache.separation = minSeparation;
    cache.type = @intCast(face_axis_a);
    cache.indexA = toU8(query.indexA);
    cache.indexB = toU8(query.indexB);

    return true;
}

fn buildFaceBContact(manifold: *LocalManifold, capacity: c_int, hullA: *const HullData, hullB: *const HullData, transformBtoA: Transform, query: SeparatingAxis, cache: *SATCache) bool {
    const transformAtoB = c.b3InvertTransform(transformBtoA);
    const flippedQuery: SeparatingAxis = .{
        .normal = c.b3Neg(query.normal),
        .separation = query.separation,
        .indexA = query.indexB,
        .indexB = query.indexA,
        .type = face_axis_a,
    };

    const touching = buildFaceAContact(manifold, capacity, hullB, hullA, transformAtoB, flippedQuery, cache);
    if (touching == false) {
        cache.* = .{};
        return false;
    }

    // Results are in frame B, need to transform them into frame A
    const matrix = c.b3MakeMatrixFromQuat(transformBtoA.q);

    // Transform and flip normal so it points from A to B, even though the B has the reference face.
    manifold.normal = c.b3Neg(c.b3MulMV(matrix, manifold.normal));

    // Transform points from frame B to frame A.
    // Also flip the pairs to ensure correct matches.
    for (manifold.points[0..len(manifold.pointCount)]) |*pt| {
        pt.point = c.b3Add(c.b3MulMV(matrix, pt.point), transformBtoA.p);
        pt.pair = c.b3FlipPair(pt.pair);
    }

    cache.type = @intCast(face_axis_b);
    cache.indexA = toU8(query.indexA);
    cache.indexB = toU8(query.indexB);

    return true;
}

fn buildEdgeContact(manifold: *LocalManifold, hullA: *const HullData, hullB: *const HullData, transformBtoA: Transform, query: SeparatingAxis, cache: *SATCache) bool {
    // Work in shapeA coordinates
    const edgesA = c.b3GetHullEdges(hullA);
    const pointsA = c.b3GetHullPoints(hullA);

    const edgesB = c.b3GetHullEdges(hullB);
    const pointsB = c.b3GetHullPoints(hullB);

    const edgeA = &edgesA[len(query.indexA)];
    const twinA = &edgesA[edgeA.twin];
    const pA = pointsA[edgeA.origin];
    const qA = pointsA[twinA.origin];
    const eA = c.b3Sub(qA, pA);

    const edgeB = &edgesB[len(query.indexB)];
    const twinB = &edgesB[edgeB.twin];
    const pB = c.b3TransformPoint(transformBtoA, pointsB[edgeB.origin]);
    const qB = c.b3TransformPoint(transformBtoA, pointsB[twinB.origin]);
    const eB = c.b3Sub(qB, pB);

    const normal = query.normal;
    var result = c.b3LineDistance(pA, eA, pB, eB);

    if (c.b3IsWithinSegments(&result) == false) {
        cache.* = .{};
        return false;
    }

    // This can slide off the end from caching
    const separation = c.b3Dot(normal, c.b3Sub(result.point2, result.point1));
    const point = c.b3MulSV(0.5, c.b3Add(result.point1, result.point2));

    // Result in frame A
    manifold.normal = normal;
    manifold.pointCount = 1;

    const pt = &manifold.points[0];
    pt.point = point;
    pt.separation = separation;
    pt.pair = c.b3MakeFeaturePair(feature_shape_a, query.indexA, feature_shape_b, query.indexB);

    // Save cache
    cache.separation = separation;
    cache.type = @intCast(edge_pair_axis);
    cache.indexA = toU8(query.indexA);
    cache.indexB = toU8(query.indexB);

    return true;
}

pub export fn b3ComputeSeparatingAxisAtWidth(hullA: *const HullData, hullB: *const HullData, xfB: Transform, earlyReturn: bool, simdWidth: c_int) c.b3AxisQuery {
    if (has_width_8 and simdWidth == 8) return c.b3ComputeSeparatingAxisW8(hullA, hullB, xfB, earlyReturn);
    return c.b3ComputeSeparatingAxisW4(hullA, hullB, xfB, earlyReturn);
}

pub export fn b3ComputeSeparatingAxis(hullA: *const HullData, hullB: *const HullData, xfB: Transform, earlyReturn: bool) c.b3AxisQuery {
    return b3ComputeSeparatingAxisAtWidth(hullA, hullB, xfB, earlyReturn, c.b3GetSIMDWidth());
}

pub export fn b3CollideHullsAtWidth(manifold: *LocalManifold, capacity: c_int, hullA: *const HullData, hullB: *const HullData, transformBtoA: Transform, cache: *SATCache, simdWidth: c_int) void {
    manifold.pointCount = 0;

    if (capacity < 4) return;

    // Work in shapeA coordinates
    const speculative = speculativeDistance();

    const linearSlop_ = linearSlop();
    const edgesA = c.b3GetHullEdges(hullA);
    const planesA = c.b3GetHullPlanes(hullA);
    const pointsA = c.b3GetHullPoints(hullA);

    const edgesB = c.b3GetHullEdges(hullB);
    const planesB = c.b3GetHullPlanes(hullB);
    const pointsB = c.b3GetHullPoints(hullB);

    cache.hit = 0;

    // Attempt to use the cache to speed up collision
    switch (cache.type) {
        c.b3_invalidAxis => {},

        c.b3_faceAxisA => {
            base.assert(cache.indexA < hullA.faceCount);

            // Check for separation using cached face
            const plane = planesA[cache.indexA];
            const searchDirectionInB = c.b3Neg(c.b3InvRotateVector(transformBtoA.q, plane.normal));

            const vertexIndex = c.b3FindHullSupportVertex(hullB, searchDirectionInB);
            const support = c.b3TransformPoint(transformBtoA, pointsB[len(vertexIndex)]);
            const separation = c.b3PlaneSeparation(plane, support);

            if (separation >= speculative) {
                // Cache hit, shapes are separated
                cache.hit = 1;
                return;
            }

            // Attempt face contact using cached feature
            const faceQuery: SeparatingAxis = .{
                .normal = plane.normal,
                .separation = 0.0,
                .indexA = cache.indexA,
                .indexB = vertexIndex,
                .type = face_axis_a,
            };

            var localCache: SATCache = .{};
            const touching = buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, faceQuery, &localCache);
            if (touching == true and c.b3AbsFloat(cache.separation - localCache.separation) < linearSlop_) {
                // Cache hit, contact points generated
                cache.hit = 1;
                return;
            }
        },

        c.b3_faceAxisB => {
            base.assert(cache.indexB < hullB.faceCount);

            // Check for separation using cached face
            const plane = planesB[cache.indexB];
            const searchDirectionInA = c.b3Neg(c.b3RotateVector(transformBtoA.q, plane.normal));

            // todo use b3GetSupportWide
            const vertexIndex = c.b3FindHullSupportVertex(hullA, searchDirectionInA);
            const support = c.b3InvTransformPoint(transformBtoA, pointsA[len(vertexIndex)]);
            const separation = c.b3PlaneSeparation(plane, support);

            if (separation >= speculative) {
                // Cache hit, shapes are separated
                cache.hit = 1;
                return;
            }

            // Attempt face contact using cached feature
            const faceQuery: SeparatingAxis = .{
                .normal = c.b3Neg(plane.normal),
                .separation = 0.0,
                .indexA = vertexIndex,
                .indexB = cache.indexB,
                .type = face_axis_b,
            };

            var localCache: SATCache = .{};
            const touching = buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, faceQuery, &localCache);
            if (touching == true and c.b3AbsFloat(cache.separation - localCache.separation) < linearSlop_) {
                // Cache hit, contact points generated
                cache.hit = 1;
                return;
            }
        },

        c.b3_edgePairAxis => {
            const indexA: usize = cache.indexA;
            const edge1 = &edgesA[indexA];
            const twin1 = &edgesA[indexA + 1];
            base.assert(edge1.twin == indexA + 1 and twin1.twin == indexA);

            const pA = pointsA[edge1.origin];
            const qA = pointsA[twin1.origin];
            const eA = c.b3Sub(qA, pA);

            const uA = planesA[edge1.face].normal;
            const vA = planesA[twin1.face].normal;

            const indexB: usize = cache.indexB;
            const edge2 = &edgesB[indexB];
            const twin2 = &edgesB[indexB + 1];
            base.assert(edge2.twin == indexB + 1 and twin2.twin == indexB);

            const pB = c.b3TransformPoint(transformBtoA, pointsB[edge2.origin]);
            const qB = c.b3TransformPoint(transformBtoA, pointsB[twin2.origin]);
            const eB = c.b3Sub(qB, pB);

            const uB = c.b3RotateVector(transformBtoA.q, planesB[edge2.face].normal);
            const vB = c.b3RotateVector(transformBtoA.q, planesB[twin2.face].normal);

            // flipping the signs of u2 and v2
            // cross(v2, u2) == cross(-v2, -u2)
            // so we still use -e2
            // but we can also use e1 = cross(u1, v1) and e2 = cross(u2, v2)
            const cba = c.b3Dot(uB, eA);
            const dba = c.b3Dot(vB, eA);
            const adc = -c.b3Dot(uA, eB);
            const bdc = -c.b3Dot(vA, eB);

            if (cba * dba < 0.0 and adc * bdc < 0.0 and cba * bdc > 0.0) {
                // Avoid nearly parallel edges that may lead to invalid separation values at the noise floor.
                const squaredTolerance = c.B3_PARALLEL_EDGE_TOL * c.B3_PARALLEL_EDGE_TOL;
                if (c.b3MaxFloat(cba * cba, dba * dba) >= squaredTolerance * c.b3LengthSquared(eA)) {
                    // Transform reference center of the first hull into local space of the second hull
                    const t = cba / (cba - dba);
                    var axis = c.b3Lerp(uB, vB, t);
                    axis = c.b3Normalize(axis);
                    const separation = c.b3Dot(axis, c.b3Sub(qA, qB));

                    if (separation > speculative) {
                        // Cache hit, shapes are separated
                        cache.hit = 1;
                        return;
                    }

                    // Try to rebuild contact from last features
                    const edgeQuery: SeparatingAxis = .{
                        .normal = c.b3Neg(axis),
                        .separation = 0.0,
                        .indexA = cache.indexA,
                        .indexB = cache.indexB,
                        .type = edge_pair_axis,
                    };

                    var localCache: SATCache = .{};
                    const touching = buildEdgeContact(manifold, hullA, hullB, transformBtoA, edgeQuery, &localCache);

                    // This separation tolerance may have a big impact on performance in some benchmarks.
                    if (touching and c.b3AbsFloat(cache.separation - localCache.separation) < linearSlop_) {
                        // Cache hit, contact point generated
                        cache.hit = 1;
                        return;
                    }
                }
            }
        },

        // This case is for testing
        c.b3_manualFaceAxisA => {
            const axisQuery = b3ComputeSeparatingAxisAtWidth(hullA, hullB, transformBtoA, false, simdWidth);
            _ = buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, axisQuery.faceA, cache);
            return;
        },

        // This case is for testing
        c.b3_manualFaceAxisB => {
            const axisQuery = b3ComputeSeparatingAxisAtWidth(hullA, hullB, transformBtoA, false, simdWidth);
            _ = buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, axisQuery.faceB, cache);
            return;
        },

        // This case is for testing
        c.b3_manualEdgePairAxis => {
            const axisQuery = b3ComputeSeparatingAxisAtWidth(hullA, hullB, transformBtoA, false, simdWidth);
            const edgeQuery = axisQuery.edge;
            if (edgeQuery.indexA != c.B3_NULL_INDEX) {
                _ = buildEdgeContact(manifold, hullA, hullB, transformBtoA, edgeQuery, cache);
            }
            return;
        },

        else => base.assert(false),
    }

    manifold.pointCount = 0;
    cache.* = .{};

    const axisQuery = b3ComputeSeparatingAxisAtWidth(hullA, hullB, transformBtoA, true, simdWidth);

    if (axisQuery.separatedFeature != invalid_axis) {
        // We found a separating axis
        cache.type = @intCast(axisQuery.separatedFeature);

        if (axisQuery.separatedFeature == face_axis_a) {
            cache.separation = axisQuery.faceA.separation;
            cache.indexA = toU8(axisQuery.faceA.indexA);
            cache.indexB = toU8(axisQuery.faceA.indexB);
        } else if (axisQuery.separatedFeature == face_axis_b) {
            cache.separation = axisQuery.faceB.separation;
            cache.indexA = toU8(axisQuery.faceB.indexA);
            cache.indexB = toU8(axisQuery.faceB.indexB);
        } else {
            base.assert(axisQuery.separatedFeature == edge_pair_axis);
            cache.separation = axisQuery.edge.separation;
            cache.indexA = toU8(axisQuery.edge.indexA);
            cache.indexB = toU8(axisQuery.edge.indexB);
        }
        return;
    }

    if (axisQuery.faceA.separation > axisQuery.faceB.separation) {
        // Face contact A
        _ = buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, axisQuery.faceA, cache);
    } else {
        // Face contact B
        _ = buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, axisQuery.faceB, cache);
    }

    const edgeQuery = axisQuery.edge;

    if (edgeQuery.indexA == c.B3_NULL_INDEX) {
        // There are no valid edge pairs (all edges parallel)
        return;
    }

    const faceSeparation = c.b3MaxFloat(axisQuery.faceA.separation, axisQuery.faceB.separation);
    const clipSeparation = cache.separation;
    const edgeTol = linearSlop_;

    // Face contact can be empty if it is not the axis of maximum separation. It can also
    // be empty in narrow cases in the speculative region. If that case was important then
    // a GJK fallback would be used. So far it doesn't seem important.
    // Create edge contact if face contact fails or edge contact is significantly better.
    if ((manifold.pointCount == 0 and edgeQuery.separation > faceSeparation) or edgeQuery.separation > clipSeparation + edgeTol) {
        base.assert(0 <= edgeQuery.indexA and edgeQuery.indexA < hullA.edgeCount);
        base.assert(0 <= edgeQuery.indexB and edgeQuery.indexB < hullB.edgeCount);

        // Edge contact
        var edgeManifold: LocalManifold = .{};
        var edgePoint: LocalManifoldPoint = .{};
        edgeManifold.points = &edgePoint;

        var edgeCache: SATCache = .{};
        _ = buildEdgeContact(&edgeManifold, hullA, hullB, transformBtoA, edgeQuery, &edgeCache);

        // It is possible with speculation to have vertex-vertex collision that is missed by SAT,
        // so edge contact yields no points. In that case perhaps the face contact has some points.
        if (edgeManifold.pointCount == 1) {
            // Copy edge manifold out, being careful to preserve manifold point buffer.
            const points = manifold.points;
            manifold.* = edgeManifold;
            manifold.points = points;
            manifold.points[0] = edgePoint;
            cache.* = edgeCache;
        }
    }
}

pub export fn b3CollideHulls(manifold: *LocalManifold, capacity: c_int, hullA: *const HullData, hullB: *const HullData, transformBtoA: Transform, cache: *SATCache) void {
    b3CollideHullsAtWidth(manifold, capacity, hullA, hullB, transformBtoA, cache, c.b3GetSIMDWidth());
}
