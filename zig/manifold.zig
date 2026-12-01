//! Port of src/manifold.c: the helpers the convex and triangle manifolds share.
//! b3ValidatePolygon is not ported: it exists only under B3_ENABLE_VALIDATION,
//! which is 0 with NDEBUG.
const std = @import("std");
const base = @import("base.zig");
const c = base.c;
const Vec3 = c.b3Vec3;
const Plane = c.b3Plane;
const FeaturePair = c.b3FeaturePair;
const ClipVertex = c.b3ClipVertex;

// This was extended to make the wedge shape get the correct incident face.
// Instead of looking directly for the most anti-parallel face, we first find the closest vertex (passed in).
// Then we look for all edges coming out of that vertex and look for the edge that is
// most perpendicular to the reference normal.
// Then from that edge, we select the adjacent face that is most anti-parallel to the reference normal.
pub export fn b3FindIncidentFace(hull: *const c.b3HullData, refNormal: Vec3, vertexIndex: c_int) c_int {
    base.assert(0 <= vertexIndex and vertexIndex < hull.vertexCount);

    const vertices = c.b3GetHullVertices(hull);
    const edges = c.b3GetHullEdges(hull);
    const planes = c.b3GetHullPlanes(hull);
    const points = c.b3GetHullPoints(hull);

    var minEdgeIndex: c_int = -1;
    var minEdgeProjection: f32 = std.math.floatMax(f32);

    const firstEdge: c_int = vertices[@intCast(vertexIndex)].edge;
    var edgeIndex = firstEdge;
    var edge = edges[@intCast(edgeIndex)];
    const edgeOrigin = points[edge.origin];
    base.assert(edge.origin == vertexIndex);

    while (true) {
        const twin = edges[edge.twin];
        const twinOrigin = points[twin.origin];

        const axis = c.b3Normalize(c.b3Sub(twinOrigin, edgeOrigin));
        const edgeProjection = c.b3AbsFloat(c.b3Dot(axis, refNormal));
        if (edgeProjection < minEdgeProjection) {
            minEdgeIndex = edgeIndex;
            minEdgeProjection = edgeProjection;
        }

        edgeIndex = twin.next;
        edge = edges[@intCast(edgeIndex)];
        base.assert(edge.origin == vertexIndex);
        if (edgeIndex == firstEdge) break;
    }
    base.assert(minEdgeIndex >= 0);

    const minEdge = edges[@intCast(minEdgeIndex)];
    const minFaceIndex1: c_int = minEdge.face;
    const minPlane1 = planes[@intCast(minFaceIndex1)];

    const minTwin = edges[minEdge.twin];
    const minFaceIndex2: c_int = minTwin.face;
    const minPlane2 = planes[@intCast(minFaceIndex2)];

    return if (c.b3Dot(minPlane1.normal, refNormal) < c.b3Dot(minPlane2.normal, refNormal)) minFaceIndex1 else minFaceIndex2;
}

pub export fn b3MakeFeaturePair(owner1: c.b3FeatureOwner, index1: c_int, owner2: c.b3FeatureOwner, index2: c_int) FeaturePair {
    base.assert(0 <= index1 and index1 <= std.math.maxInt(u8));
    base.assert(0 <= index2 and index2 <= std.math.maxInt(u8));

    return .{
        .index1 = @intCast(index1),
        .owner1 = @intCast(owner1),
        .index2 = @intCast(index2),
        .owner2 = @intCast(owner2),
    };
}

// This logic seems wrong but it is designed so that choosing
// face A or B as the reference face does not change the resulting
// feature pair. This way the contact impulses are persisted even
// if there is reference face flip-flop. This is verified in the
// HullAndHull sample using the b3SATCache with a manual feature
// specified such as b3_manualFaceAxisA.
pub export fn b3FlipPair(pair_in: FeaturePair) FeaturePair {
    var pair = pair_in;
    base.assert(pair.owner1 == 0 or pair.owner1 == 1);
    base.assert(pair.owner2 == 0 or pair.owner2 == 1);
    std.mem.swap(u8, &pair.owner1, &pair.owner2);
    pair.owner1 = 1 - pair.owner1;
    pair.owner2 = 1 - pair.owner2;
    std.mem.swap(u8, &pair.index1, &pair.index2);
    return pair;
}

pub export fn b3ClipPolygon(out: [*]ClipVertex, polygon: [*]ClipVertex, count: c_int, clipPlane: Plane, edge: c_int, refPlane: Plane) c_int {
    base.assert(count >= 3);

    var vertex1 = polygon[@intCast(count - 1)];
    var distance1 = c.b3PlaneSeparation(clipPlane, vertex1.position);
    var outCount: usize = 0;

    for (polygon[0..@intCast(count)]) |vertex2| {
        const distance2 = c.b3PlaneSeparation(clipPlane, vertex2.position);

        // Clip edge against plane (Sutherland-Hodgman clipping)
        if (distance1 <= 0.0 and distance2 <= 0.0) {
            // Both vertices are behind the plane - keep vertex2
            out[outCount] = vertex2;
            outCount += 1;
        } else if (distance1 <= 0.0 and distance2 > 0.0) {
            // Vertex1 is behind of the plane, vertex2 is in front -> intersection point
            const fraction = distance1 / (distance1 - distance2);
            const position = c.b3MulAdd(vertex1.position, fraction, c.b3Sub(vertex2.position, vertex1.position));

            // Keep intersection point and adjust outgoing edge
            var vertex: ClipVertex = .{ .position = position, .separation = c.b3PlaneSeparation(refPlane, position), .pair = vertex2.pair };
            vertex.pair.owner2 = c.b3_featureShapeA;
            vertex.pair.index2 = @intCast(edge);
            out[outCount] = vertex;
            outCount += 1;
        } else if (distance2 <= 0.0 and distance1 > 0.0) {
            // Vertex1 is in front, vertex2 is behind of the plane, -> intersection point
            const fraction = distance1 / (distance1 - distance2);
            const position = c.b3MulAdd(vertex1.position, fraction, c.b3Sub(vertex2.position, vertex1.position));

            // Keep intersection point and adjust incoming edge
            var vertex: ClipVertex = .{ .position = position, .separation = c.b3PlaneSeparation(refPlane, position), .pair = vertex1.pair };
            vertex.pair.owner1 = c.b3_featureShapeA;
            vertex.pair.index1 = @intCast(edge);
            out[outCount] = vertex;
            outCount += 1;

            // And also keep vertex2
            out[outCount] = vertex2;
            outCount += 1;
        }

        // Keep vertex2 as starting vertex for next edge
        vertex1 = vertex2;
        distance1 = distance2;
    }

    return @intCast(outCount);
}
