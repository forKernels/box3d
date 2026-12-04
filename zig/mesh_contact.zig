//! Port of src/mesh_contact.c: contact manifolds between a mesh (or height
//! field) and a convex shape. Triangles are collided one by one, filtered for
//! ghost collisions against their neighbors, then clustered by normal and
//! reduced to at most B3_MAX_MANIFOLD_POINTS per cluster.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

/// b3SetW4 without the C call. NEON's b3SetW4 loads through vld1q_f32, a builtin
/// translate-c cannot translate, so on aarch64 the call became an undefined extern
/// (libbox3d.a shipped U b3SetW4). Where b3FloatW4 is a vector, build it here, lane
/// order a, b, c, d as _mm_setr_ps / vld1q_f32; elsewhere (scalar struct) call C.
inline fn setW4(a: f32, b: f32, cc: f32, d: f32) c.b3FloatW4 {
    if (comptime @typeInfo(c.b3FloatW4) == .vector) return .{ a, b, cc, d };
    return c.b3SetW4(a, b, cc, d);
}

const Vec3 = c.b3Vec3;
const Vec2 = c.b3Vec2;
const Point2D = c.b3Point2D;
const LocalManifold = c.b3LocalManifold;
const LocalManifoldPoint = c.b3LocalManifoldPoint;

// B3_FORCE_GHOST_COLLISIONS is 0: ghost collisions are always handled.
const max_points_per_triangle = 32;
const initial_triangle_capacity = 512;
/// Above this point count it is worth culling interior points prior to the regular culling algorithm.
const cull_filter_threshold = 64;
/// If the cull filter leaves this many points then fallback to a linear tests for the first to points.
const cull_sweep_threshold = 256;
/// 1.0027 degrees. f32, not comptime_float: tolerance * tolerance must round as the C's float does.
const neighbor_tolerance: f32 = 0.0175;
const flt_max = std.math.floatMax(f32);

comptime {
    // The C's #else branch (b3Hull2D / b3SimplifyHull2D) is dead at 4 and not ported.
    if (c.B3_MAX_MANIFOLD_POINTS != 4) @compileError("mesh_contact.zig ports only the B3_MAX_MANIFOLD_POINTS == 4 culling");
}

// constants.h's length macros call b3GetLengthUnitsPerMeter() at run time.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}
fn speculativeDistance() f32 {
    return 4.0 * linearSlop();
}
fn meshRestOffset() f32 {
    return 1.0 * linearSlop();
}
fn overlapSlop() f32 {
    return 0.1 * linearSlop();
}
fn maxAabbMargin() f32 {
    return 0.05 * c.b3GetLengthUnitsPerMeter();
}

/// b3Bump of n items as a slice. b3Bump(0) is NULL, which becomes an empty slice.
fn bump(comptime T: type, arena: *c.b3Arena, n: usize) []T {
    const p = c.b3Bump(arena, @intCast(n * @sizeOf(T))) orelse return &.{};
    return @as([*]T, @ptrCast(@alignCast(p)))[0..n];
}

fn localPoints(manifold: *const LocalManifold) []LocalManifoldPoint {
    return manifold.points[0..@intCast(manifold.pointCount)];
}

/// The contact's triangle cache as a slice (data is NULL while the array is empty).
fn triangleCacheSlice(meshContact: *c.b3MeshContact) []c.b3TriangleCache {
    const n: usize = @intCast(meshContact.triangleCache.count);
    return if (n == 0) &.{} else meshContact.triangleCache.data[0..n];
}

/// shape.h's b3GetShapeMaterials, whose translation does not compile (its cast drops const). A single
/// material shape presents its inline material as a one element array.
fn shapeMaterials(shape: *const c.b3Shape) [*]const c.b3SurfaceMaterial {
    const materials: ?[*]const c.b3SurfaceMaterial = shape.materials;
    return materials orelse @ptrCast(&shape.material);
}

fn bit(i: usize) u32 {
    return @as(u32, 1) << @intCast(i);
}

// simd.h helpers whose SSE intrinsics translate-c leaves as unresolved externs (_mm_min_ps,
// _mm_max_ps, _mm_cmplt_ps, _mm_cmpgt_ps, _mm_movemask_ps), with the same lane semantics.
const W4 = c.b3FloatW4;

/// MINPS: the second operand unless a < b, so NaN and -0/+0 ties match.
fn minW4(a: W4, b: W4) W4 {
    return @select(f32, a < b, a, b);
}

/// MAXPS: the second operand unless a > b.
fn maxW4(a: W4, b: W4) W4 {
    return @select(f32, a > b, a, b);
}

/// b3MoveMaskW4(b3LessThanW4(a, b)): ordered compare (NaN lanes false), lane i in bit i.
fn lessThanMask(a: W4, b: W4) u32 {
    return @as(u4, @bitCast(a < b));
}

/// b3MoveMaskW4(b3GreaterThanW4(a, b)).
fn greaterThanMask(a: W4, b: W4) u32 {
    return @as(u4, @bitCast(a > b));
}

const TriangleQuery = struct {
    arena: *c.b3Arena,
    /// The capacity is indices.len.
    indices: []c_int,
    count: usize = 0,

    fn init(arena: *c.b3Arena) TriangleQuery {
        return .{ .arena = arena, .indices = bump(c_int, arena, initial_triangle_capacity) };
    }

    fn found(self: *const TriangleQuery) []c_int {
        return self.indices[0..self.count];
    }
};

fn collectTriangleIndex(_: Vec3, _: Vec3, _: Vec3, triangleIndex: c_int, context: ?*anyopaque) callconv(.c) bool {
    const query: *TriangleQuery = @ptrCast(@alignCast(context.?));
    if (query.count == query.indices.len) {
        const indices = bump(c_int, query.arena, 2 * query.indices.len);
        @memcpy(indices[0..query.count], query.indices);
        query.indices = indices;
    }

    query.indices[query.count] = triangleIndex;
    query.count += 1;
    return true;
}

fn refreshCache(contact: *c.b3Contact, shapeA: *const c.b3Shape, xfA: c.b3WorldTransform, bounds: *const c.b3AABB, arenaCopy: c.b3Arena) void {
    base.assert(shapeA.type == c.b3_meshShape or shapeA.type == c.b3_heightShape);
    var arena = arenaCopy;

    const meshContact = &contact.unnamed_0.meshContact;

    // If the dynamic body didn't move out of the cached query bounds we are done!
    if (c.b3AABB_Contains(meshContact.queryBounds, bounds.*)) {
        if (shapeA.type == c.b3_meshShape) {
            for (triangleCacheSlice(meshContact)) |entry| {
                base.assert(0 <= entry.triangleIndex and entry.triangleIndex < shapeA.unnamed_0.mesh.data.*.triangleCount);
            }
        }

        return;
    }

    // Enlarge to the query bounds to absorb small movement
    const radius = maxAabbMargin() + speculativeDistance();
    const extension: Vec3 = .{ .x = radius, .y = radius, .z = radius };
    meshContact.queryBounds.lowerBound = c.b3Sub(bounds.lowerBound, extension);
    meshContact.queryBounds.upperBound = c.b3Add(bounds.upperBound, extension);

    // Query triangles
    var query = TriangleQuery.init(&arena);

    // Bounds are in world space. Convert to the local mesh frame. The broadphase bounds are float,
    // so the demoted mesh transform is the matching float world frame (exact in float mode).
    const meshTransform = c.b3ToRelativeTransform(xfA, c.b3Pos_zero);
    const localBounds = c.b3AABB_Transform(c.b3InvertTransform(meshTransform), meshContact.queryBounds);
    if (shapeA.type == c.b3_meshShape) {
        c.b3QueryMesh(&shapeA.unnamed_0.mesh, localBounds, &collectTriangleIndex, &query);
    } else {
        base.assert(shapeA.type == c.b3_heightShape);
        c.b3QueryHeightField(shapeA.unnamed_0.heightField, localBounds, &collectTriangleIndex, &query);
    }

    // Triangle indices must be sorted to match caches. (B3_VALIDATE, compiled out: B3_ENABLE_VALIDATION is 0.)
    const triangleIndices = query.found();

    // Create new contact cache and match with old one
    const oldCache = triangleCacheSlice(meshContact);
    const contactCache = bump(c.b3ContactCache, &arena, triangleIndices.len);

    var index2: usize = 0;
    for (triangleIndices, contactCache) |triangleIndex, *cache| {
        cache.* = std.mem.zeroes(c.b3ContactCache);

        while (index2 < oldCache.len and oldCache[index2].triangleIndex < triangleIndex) {
            index2 += 1;
        }

        if (index2 < oldCache.len and oldCache[index2].triangleIndex == triangleIndex) {
            cache.* = oldCache[index2].cache;
        }
    }

    // Save new cache
    array.resize(&meshContact.triangleCache, @intCast(triangleIndices.len));
    for (triangleIndices, contactCache, 0..) |triangleIndex, cache, i| {
        meshContact.triangleCache.data[i] = .{ .triangleIndex = triangleIndex, .cache = cache };

        if (shapeA.type == c.b3_meshShape) {
            base.assert(0 <= triangleIndex and triangleIndex < shapeA.unnamed_0.mesh.data.*.triangleCount);
        }
    }
}

/// Returns true if (score, separation) should replace (bestScore, bestSeparation).
fn isBetterCullCandidate(score: f32, separation: f32, bestScore: f32, bestSeparation: f32, scoreTol: f32, separationTol: f32) bool {
    if (score > bestScore + scoreTol) {
        return true;
    }
    if (score < bestScore - scoreTol) {
        return false;
    }

    // Break the tie using separation
    return separation < bestSeparation - separationTol;
}

/// Find the farthest point from the base point.
fn findFarthestCullPoint(points: []const Point2D, index: usize, scoreTol: f32, separationTol: f32) ?usize {
    const origin = points[index].p;
    var bestScore: f32 = 0.0;
    var bestSeparation: f32 = flt_max;
    var bestIndex: ?usize = null;
    for (points, 0..) |point, i| {
        if (i == index) {
            continue;
        }

        const score = c.b3DistanceSquared2(origin, point.p);
        if (isBetterCullCandidate(score, point.separation, bestScore, bestSeparation, scoreTol, separationTol)) {
            bestIndex = i;
            bestScore = score;
            bestSeparation = point.separation;
        }
    }

    return bestIndex;
}

/// Reduces points to at most 4 in place, returns the new count.
fn cullPoints(points: []Point2D, sweep: bool) usize {
    const count = points.len;
    if (count <= 1) {
        return count;
    }

    const tol = 0.25 * linearSlop();
    const tolSqr = tol * tol;
    const separationTol = linearSlop();

    var finalPoints: [4]Point2D = undefined;

    var bestScore: f32 = 0.0;
    var bestSeparation: f32 = flt_max;
    var bestIndex1: ?usize = null;
    var bestIndex2: ?usize = null;

    if (sweep) {
        // Arbitrary search direction.
        const axis: Vec2 = .{ .x = 0.92106099, .y = 0.38941834 };
        var startIndex: usize = 0;
        var startScore = c.b3Dot2(axis, points[0].p);
        var startSeparation = points[0].separation;
        for (points[1..], 1..) |point, i| {
            const score = c.b3Dot2(axis, point.p);
            if (isBetterCullCandidate(score, point.separation, startScore, startSeparation, tol, separationTol)) {
                startIndex = i;
                startScore = score;
                startSeparation = point.separation;
            }
        }

        bestIndex1 = findFarthestCullPoint(points, startIndex, tolSqr, separationTol);
        base.assert(bestIndex1 != null);
        bestIndex2 = findFarthestCullPoint(points, bestIndex1.?, tolSqr, separationTol);
        base.assert(bestIndex2 != null);
        bestScore = c.b3DistanceSquared2(points[bestIndex1.?].p, points[bestIndex2.?].p);
    } else {
        // Step 1: the two points with the largest distance, ties broken by deepest combined separation
        for (points, 0..) |point1, i| {
            const p1 = point1.p;
            for (points[i + 1 ..], i + 1..) |point2, j| {
                const score = c.b3DistanceSquared2(p1, point2.p);
                // Separation sum heuristic
                const separation = point1.separation + point2.separation;

                if (isBetterCullCandidate(score, separation, bestScore, bestSeparation, tolSqr, separationTol)) {
                    bestIndex1 = i;
                    bestIndex2 = j;
                    bestScore = score;
                    bestSeparation = separation;
                }
            }
        }
    }

    if (bestScore < tolSqr) {
        // Choose deepest point
        var deepestIndex: usize = 0;
        for (points[1..], 1..) |point, i| {
            if (point.separation < points[deepestIndex].separation) {
                deepestIndex = i;
            }
        }

        if (deepestIndex != 0) {
            points[0] = points[deepestIndex];
        }
        return 1;
    }

    // Set whenever bestScore left 0 (tolSqr > 0), as in the C.
    const index1 = bestIndex1.?;
    const index2 = bestIndex2.?;
    finalPoints[0] = points[index1];
    finalPoints[1] = points[index2];

    if (count == 2) {
        points[0..2].* = finalPoints[0..2].*;
        return 2;
    }

    // First anchor point
    const a = finalPoints[0].p;

    // Second anchor point
    var b = finalPoints[1].p;
    var ba = c.b3Sub2(b, a);

    // Step 2: find the point with the maximum triangular area, ties broken by deepest separation
    bestScore = 0.0;
    bestSeparation = flt_max;
    var bestIndex3: ?usize = null;
    var bestSignedArea: f32 = 0.0;
    for (points, 0..) |point, i| {
        // Skip best points 1 and 2 rather than culling them. This preserves order under octogon culling.
        if (i == index1 or i == index2) {
            continue;
        }

        const signedArea = c.b3Cross2(ba, c.b3Sub2(point.p, a));
        const score = c.b3AbsFloat(signedArea);

        if (isBetterCullCandidate(score, point.separation, bestScore, bestSeparation, tolSqr, separationTol)) {
            bestSignedArea = signedArea;
            bestScore = score;
            bestSeparation = point.separation;
            bestIndex3 = i;
        }
    }

    const index3 = bestIndex3 orelse {
        // All points collinear
        points[0..2].* = finalPoints[0..2].*;
        return 2;
    };

    // Store best point
    finalPoints[2] = points[index3];

    if (count == 3) {
        points[0..3].* = finalPoints[0..3].*;
        return 3;
    }

    // Step 4: get the point that adds the most area outside the current triangle

    // Third anchor
    var anchorC = finalPoints[2].p;

    // Ensure CCW ordering
    if (bestSignedArea < 0.0) {
        std.mem.swap(Vec2, &b, &anchorC);
        ba = c.b3Sub2(b, a);
    }

    const cb = c.b3Sub2(anchorC, b);
    const ac = c.b3Sub2(a, anchorC);

    bestScore = 0.0;
    bestSeparation = flt_max;
    var bestIndex4: ?usize = null;
    for (points, 0..) |point, i| {
        if (i == index1 or i == index2 or i == index3) {
            continue;
        }

        const p = point.p;
        const area1 = c.b3Cross2(c.b3Sub2(p, a), ba);
        const area2 = c.b3Cross2(c.b3Sub2(p, b), cb);
        const area3 = c.b3Cross2(c.b3Sub2(p, anchorC), ac);
        const score = c.b3MaxFloat(area1, c.b3MaxFloat(area2, area3));

        // Use the area tolerance for collinear points and hysteresis
        if (isBetterCullCandidate(score, point.separation, bestScore, bestSeparation, tolSqr, separationTol)) {
            bestScore = score;
            bestSeparation = point.separation;
            bestIndex4 = i;
        }
    }

    const index4 = bestIndex4 orelse {
        // No additional area
        points[0..3].* = finalPoints[0..3].*;
        return 3;
    };

    // Store best point
    finalPoints[3] = points[index4];

    // Full quad
    points[0..4].* = finalPoints;
    return 4;
}

/// Drop interior points before computing the farthest two points. This is faster than brute-force O(N^2).
fn dropInteriorPoints(points: []Point2D, margin: f32) usize {
    var extremes: [8]usize = @splat(0);
    const p0 = points[0].p;
    var bests = [8]f32{ p0.x, p0.x + p0.y, p0.y, p0.y - p0.x, -p0.x, -p0.x - p0.y, -p0.y, p0.x - p0.y };

    // Find the maximum offsets in the octogon.
    for (points[1..], 1..) |point, i| {
        const p = point.p;
        const values = [8]f32{ p.x, p.x + p.y, p.y, p.y - p.x, -p.x, -p.x - p.y, -p.y, p.x - p.y };
        for (values, &bests, &extremes) |value, *best, *extreme| {
            if (value > best.*) {
                best.* = value;
                extreme.* = i;
            }
        }
    }

    // Build 8 planes as an approximate convex hull for culling.
    var normals: [8]Vec2 = undefined;
    var offsets: [8]f32 = undefined;
    var edgeCount: usize = 0;
    for (0..8) |k| {
        const a = points[extremes[k]].p;
        const b = points[extremes[(k + 1) & 7]].p;
        const normal: Vec2 = .{ .x = a.y - b.y, .y = b.x - a.x };
        const length = c.b3Length2(normal);
        if (length == 0.0) {
            continue;
        }

        normals[edgeCount] = normal;
        offsets[edgeCount] = c.b3Dot2(normal, a) + margin * length;
        edgeCount += 1;
    }

    if (edgeCount < 3) {
        return points.len;
    }

    // Cull points.
    var keptCount: usize = 0;
    for (0..points.len) |i| {
        const p = points[i].p;
        const interior = for (normals[0..edgeCount], offsets[0..edgeCount]) |normal, offset| {
            if (c.b3Dot2(normal, p) <= offset) break false;
        } else true;

        if (!interior) {
            points[keptCount] = points[i];
            keptCount += 1;
        }
    }

    return keptCount;
}

/// Fallback if culling leads to all points separated. Rare. `hull` is the whole point
/// buffer, its first keptCount entries the culled points (the C may write hull[0] at keptCount 0).
fn keepDeepestPoint(hull: []Point2D, keptCount: usize, points: []const LocalManifoldPoint, origin: Vec3, u: Vec3, v: Vec3) void {
    const kept = hull[0..keptCount];

    var deepest: usize = 0;
    for (points[1..], 1..) |point, i| {
        if (point.separation < points[deepest].separation) {
            deepest = i;
        }
    }

    var keptSeparation: f32 = flt_max;
    for (kept) |k| {
        if (k.originalIndex == deepest) {
            return;
        }

        keptSeparation = c.b3MinFloat(keptSeparation, points[@intCast(k.originalIndex)].separation);
    }

    const separation = points[deepest].separation;
    if (separation <= 0.0 or separation >= keptSeparation - linearSlop()) {
        return;
    }

    var replaceIndex: usize = 0;
    var bestArea: f32 = -1.0;
    for (0..kept.len) |candidate| {
        var ring: [c.B3_MAX_MANIFOLD_POINTS]Vec2 = undefined;
        for (kept, ring[0..kept.len], 0..) |k, *corner, i| {
            const index: usize = if (i == candidate) deepest else @intCast(k.originalIndex);
            const d = c.b3Sub(points[index].point, origin);
            corner.* = .{ .x = c.b3Dot(d, u), .y = c.b3Dot(d, v) };
        }

        const ringCount = kept.len;
        var area: f32 = 0.0;
        for (0..ringCount) |i| {
            for (i + 1..ringCount) |j| {
                for (j + 1..ringCount) |k| {
                    const signedArea = c.b3Cross2(c.b3Sub2(ring[j], ring[i]), c.b3Sub2(ring[k], ring[i]));
                    area = c.b3MaxFloat(area, c.b3AbsFloat(signedArea));
                }
            }
        }

        if (area > bestArea) {
            bestArea = area;
            replaceIndex = candidate;
        }
    }

    hull[replaceIndex].originalIndex = @intCast(deepest);
}

/// Reduces a cluster's points in place, returns the new count.
fn reduceCluster(points: []LocalManifoldPoint, normal: Vec3, arenaCopy: c.b3Arena) usize {
    const targetCount = 1;
    if (points.len <= targetCount) {
        return points.len;
    }

    var arena = arenaCopy;
    const pts = bump(Point2D, &arena, points.len);
    const u = c.b3Perp(normal);
    const v = c.b3Cross(normal, u);
    const origin = points[0].point;

    for (points, pts, 0..) |point, *pt, i| {
        const d = c.b3Sub(point.point, origin);
        pt.p = .{ .x = c.b3Dot(d, u), .y = c.b3Dot(d, v) };
        pt.separation = point.separation;
        pt.originalIndex = @intCast(i);
    }

    const count2 = if (points.len <= cull_filter_threshold) cullPoints(pts, false) else blk: {
        // Many points. Reduce point count using bounding octogon.
        const keptCount = dropInteriorPoints(pts, 0.25 * linearSlop());
        break :blk cullPoints(pts[0..keptCount], keptCount > cull_sweep_threshold);
    };
    base.assert(count2 <= c.B3_MAX_MANIFOLD_POINTS);

    keepDeepestPoint(pts, count2, points, origin, u, v);

    var finalPoints: [c.B3_MAX_MANIFOLD_POINTS]LocalManifoldPoint = undefined;
    for (pts[0..count2], finalPoints[0..count2]) |pt, *final| {
        const index = pt.originalIndex;
        base.assert(0 <= index and index < points.len);
        final.* = points[@intCast(index)];
    }

    @memcpy(points[0..count2], finalPoints[0..count2]);
    return count2;
}

/// extern: the arena size of a cluster array matches the C's b3Cluster.
const Cluster = extern struct {
    manifoldNormal: Vec3,
    triangleNormal: Vec3,
    points: [*]LocalManifoldPoint,
    pointCapacity: c_int,
    pointCount: c_int,
};

const NeighborResult = enum {
    /// Admit for flat edges.
    admit,
    /// Skip for convex edges.
    skip,
    /// Snap for concave edges.
    snap,
    /// Drop for a cliff.
    drop,
};

/// Cross product of triangle edge with neighbor triangle normal. A vector pointing away from the edge
/// in the neighbor triangle plane towards its center.
/// tangent = cross(e, n)
fn getNeighborTangent(shape: *const c.b3Shape, triangleIndex: c_int, vertices: *const [3]Vec3, meshToLocal: c.b3Matrix3, edgeIndex: usize, tangent: *Vec3) bool {
    var neighborNormal: Vec3 = undefined;

    const haveNeighbor = c.b3GetNeighborNormal(shape, triangleIndex, @intCast(edgeIndex), &neighborNormal);
    if (!haveNeighbor) {
        // Cliff edge axis along negative triangle normal.
        tangent.* = c.b3Neg(c.b3MakeNormalFromPoints(vertices[0], vertices[1], vertices[2]));
        return false;
    }

    neighborNormal = c.b3MulMV(meshToLocal, neighborNormal);
    const edge = c.b3Normalize(c.b3Sub(vertices[(edgeIndex + 1) % 3], vertices[edgeIndex]));
    tangent.* = c.b3Cross(edge, neighborNormal);
    return true;
}

/// Is the normal in the vertex Voronoi region?
fn isInVertexRegion(vertices: *const [3]Vec3, vertexIndex: usize, normal: Vec3) bool {
    const vertex = vertices[vertexIndex];
    const next = vertices[if (vertexIndex < 2) vertexIndex + 1 else 0];
    const previous = vertices[if (vertexIndex > 0) vertexIndex - 1 else 2];
    const e1 = c.b3Sub(next, vertex);
    const e2 = c.b3Sub(previous, vertex);
    return c.b3Dot(normal, e1) <= 0.0 and c.b3Dot(normal, e2) <= 0.0;
}

/// This is used to avoid ghost collisions at vertices. It is called rarely.
/// trees25 : 2.6%
/// mesh_drop : 0.04%
fn isInVertexCone(shape: *const c.b3Shape, triangleIndex: c_int, vertexIndex: usize, meshToLocal: c.b3Matrix3, normal: Vec3) bool {
    const meshNormal = c.b3MulMV(c.b3Transpose(meshToLocal), normal);
    const tolerance = neighbor_tolerance;

    if (shape.type == c.b3_meshShape) {
        return c.b3IsInMeshVertexRing(&shape.unnamed_0.mesh, triangleIndex, @intCast(vertexIndex), meshNormal, tolerance);
    }

    base.assert(shape.type == c.b3_heightShape);
    const toleranceSquared = tolerance * tolerance;
    const heightField = shape.unnamed_0.heightField;

    const triangle = c.b3GetHeightFieldTriangle(heightField, triangleIndex);
    const indices = [3]c_int{ triangle.i1, triangle.i2, triangle.i3 };
    const vertex = indices[vertexIndex];

    var fanTriangles: [6]c_int = undefined;
    const fanCount = c.b3GetHeightFieldVertexTriangles(heightField, vertex, &fanTriangles);

    for (fanTriangles[0..@intCast(fanCount)]) |fanIndex| {
        const fan = c.b3GetHeightFieldTriangle(heightField, fanIndex);
        const fanIndices = [3]c_int{ fan.i1, fan.i2, fan.i3 };
        const k: usize = if (fanIndices[0] == vertex) 0 else if (fanIndices[1] == vertex) 1 else 2;
        base.assert(fanIndices[k] == vertex);

        const next = if (k < 2) k + 1 else 0;
        const previous = if (k > 0) k - 1 else 2;
        const edges = [2]Vec3{ c.b3Sub(fan.vertices[next], fan.vertices[k]), c.b3Sub(fan.vertices[previous], fan.vertices[k]) };
        const edgeIndices = [2]usize{ k, previous };

        for (edges, edgeIndices) |edge, edgeIndex| {
            const lean = c.b3Dot(meshNormal, edge);
            if (lean > 0.0 and lean * lean > toleranceSquared * c.b3LengthSquared(edge)) {
                return false;
            }

            var neighborNormal: Vec3 = undefined;
            if (!c.b3GetNeighborNormal(shape, fanIndex, @intCast(edgeIndex), &neighborNormal)) {
                // Cliff at boundary or hole.
                const fanNormal = c.b3MakeNormalFromPoints(fan.vertices[0], fan.vertices[1], fan.vertices[2]);
                if (c.b3Dot(meshNormal, fanNormal) < -tolerance) {
                    return false;
                }
            }
        }
    }

    return true;
}

/// Check the vertex flags to determined if this normal is admissible.
fn admitsVertexNormal(shape: *const c.b3Shape, triangleIndex: c_int, vertices: *const [3]Vec3, vertexIndex: usize, meshToLocal: c.b3Matrix3, normal: Vec3) bool {
    if (!isInVertexRegion(vertices, vertexIndex, normal)) {
        // Not in the vertex region so this vertex cannot admit the normal.
        return false;
    }

    if (!c.b3IsConvexVertex(shape, triangleIndex, @intCast(vertexIndex))) {
        return false;
    }

    return isInVertexCone(shape, triangleIndex, vertexIndex, meshToLocal, normal);
}

/// Voronoi test of an edge or vertex normal against the neighbor normals. ownerEdge is
/// B3_NULL_INDEX in the C.
fn testNeighbors(shape: *const c.b3Shape, triangleIndex: c_int, vertices: *const [3]Vec3, meshToLocal: c.b3Matrix3, feature: c.b3TriangleFeature, candidateNormal: Vec3, ownerEdge: *?usize) NeighborResult {
    ownerEdge.* = null;

    var edges = [2]usize{ 0, 0 };
    var edgeCount: usize = 1;
    var vertexIndex: ?usize = null;

    switch (feature) {
        c.b3_featureEdge1 => edges[0] = 0,
        c.b3_featureEdge2 => edges[0] = 1,
        c.b3_featureEdge3 => edges[0] = 2,
        c.b3_featureVertex1 => {
            edges = .{ 0, 2 };
            edgeCount = 2;
            vertexIndex = 0;
        },
        c.b3_featureVertex2 => {
            edges = .{ 0, 1 };
            edgeCount = 2;
            vertexIndex = 1;
        },
        c.b3_featureVertex3 => {
            edges = .{ 1, 2 };
            edgeCount = 2;
            vertexIndex = 2;
        },
        else => return .admit,
    }

    const triangleNormal = c.b3MakeNormalFromPoints(vertices[0], vertices[1], vertices[2]);
    const tolerance = neighbor_tolerance;
    var admit = true;
    var convex = false;

    for (edges[0..edgeCount]) |edge| {
        // neighborTangent = cross(edgeAxis, neighborTriangleNormal)
        var neighborTangent: Vec3 = undefined;
        const haveNeighbor = getNeighborTangent(shape, triangleIndex, vertices, meshToLocal, edge, &neighborTangent);

        // Does the candidate normal lean into the neighbor's face region?
        const admitted = c.b3Dot(candidateNormal, neighborTangent) <= tolerance;
        if (!admitted and haveNeighbor and ownerEdge.* == null) {
            ownerEdge.* = edge;
        }

        admit = admit and admitted;

        // Convex if at least one edge is convex.
        convex = convex or c.b3Dot(triangleNormal, neighborTangent) < -tolerance;
    }

    if (admit) {
        const vertex = vertexIndex orelse return .admit;
        if (isInVertexCone(shape, triangleIndex, vertex, meshToLocal, candidateNormal)) {
            return .admit;
        }

        return if (isInVertexRegion(vertices, vertex, candidateNormal)) .skip else .snap;
    }

    // Check vertex area first to avoid a saddle tunnel.
    if (vertexIndex) |vertex| {
        if (isInVertexRegion(vertices, vertex, candidateNormal) and
            isInVertexCone(shape, triangleIndex, vertex, meshToLocal, candidateNormal))
        {
            return .admit;
        }
    }

    if (convex) {
        // Edge is convex. Drop for a cliff with no deep consideration.
        return if (ownerEdge.* == null) .drop else .skip;
    }

    return .snap;
}

/// Classify a clipped hull point relative to the triangle features. ORs into the vertex and edge masks.
/// Returns false if the point isn't close to an edge or vertex.
fn classifyHullFacePoint(vertices: *const [3]Vec3, triangleNormal: Vec3, point: Vec3, pair: c.b3FeaturePair, vertexMask: *u32, edgeMask: *u32) bool {
    base.assert(pair.owner1 != pair.owner2 or pair.index1 != pair.index2);

    const slop = linearSlop();

    var edges: [3]usize = undefined;
    var edgeCount: usize = 0;
    if (pair.owner1 == c.b3_featureShapeA) {
        edges[edgeCount] = pair.index1;
        edgeCount += 1;
    }

    if (pair.owner2 == c.b3_featureShapeA and (edgeCount == 0 or pair.index2 != edges[0])) {
        edges[edgeCount] = pair.index2;
        edgeCount += 1;
    }

    if (edgeCount == 0) {
        // Close to an edge?
        for (0..3) |i| {
            const vertex = vertices[i];
            const edge = c.b3Normalize(c.b3Sub(vertices[if (i < 2) i + 1 else 0], vertex));
            const inwardTangent = c.b3Cross(triangleNormal, edge);
            if (c.b3Dot(inwardTangent, c.b3Sub(point, vertex)) <= slop) {
                edges[edgeCount] = i;
                edgeCount += 1;
            }
        }
    }

    if (edgeCount == 0 or edgeCount == 3) {
        // Not close to any triangle edge or triangle is very small.
        return false;
    }

    if (edgeCount == 2) {
        // Close to two edges, mask the shared vertex.
        const a = edges[0];
        const b = edges[1];
        const vertex = if ((if (a < 2) a + 1 else 0) == b) b else a;
        vertexMask.* |= bit(vertex);
        return true;
    }

    base.assert(edgeCount == 1);

    // Close to only one edge. Determine if it should be classified as a vertex or edge point.
    const edge = edges[0];
    const next = if (edge < 2) edge + 1 else 0;
    if (c.b3DistanceSquared(point, vertices[edge]) <= slop * slop) {
        vertexMask.* |= bit(edge);
    } else if (c.b3DistanceSquared(point, vertices[next]) <= slop * slop) {
        vertexMask.* |= bit(next);
    } else {
        edgeMask.* |= bit(edge);
    }

    return true;
}

fn isSubset(mask: u32, allowed: u32) bool {
    return (mask & ~allowed) == 0;
}

/// Voronoi test of neighbors based on deepest point.
/// Ghost collisions arise when the chose manifold normal does not align with what GJK would give with slight separation.
/// A non-ghosting normal must be within the Voronoi regions the triangles face, edges, and vertices. However, even
/// normals within the Voronoi regions can ghost. So we use the deepest point as a proxy for what GJK would yield with
/// slight separation.
fn testHullFaceNeighbors(shape: *const c.b3Shape, triangleIndex: c_int, vertices: *const [3]Vec3, meshToLocal: c.b3Matrix3, manifold: *const LocalManifold, nearFeature: *c.b3TriangleFeature) NeighborResult {
    nearFeature.* = c.b3_featureNone;
    const normal = manifold.normal;
    const triangleNormal = c.b3MakeNormalFromPoints(vertices[0], vertices[1], vertices[2]);
    const tolerance = neighbor_tolerance;
    const cosAngle = c.b3Dot(normal, triangleNormal);
    if (cosAngle > 0.0 and cosAngle * cosAngle >= 1.0 - tolerance * tolerance) {
        // Face normal (flipped to point from A to B) is parallel to triangle normal.
        return .admit;
    }

    const points = localPoints(manifold);
    var minSeparation = points[0].separation;
    for (points[1..]) |point| {
        minSeparation = c.b3MinFloat(minSeparation, point.separation);
    }

    // Determine if the overlapped points are on the triangle face or boundary. Classify
    // considering all points within slop of deepest point.
    const depthLimit = minSeparation + linearSlop();
    var vertexMask: u32 = 0;
    var edgeMask: u32 = 0;
    var onFace = false;
    for (points) |*manifoldPoint| {
        if (manifoldPoint.separation > depthLimit) {
            continue;
        }

        // Clip points were moved onto the hull face, step back along the normal to the triangle.
        const point = c.b3MulSub(manifoldPoint.point, manifoldPoint.separation, normal);
        const onBoundary = classifyHullFacePoint(vertices, triangleNormal, point, manifoldPoint.pair, &vertexMask, &edgeMask);

        onFace = onFace or !onBoundary;
    }

    const vertexFeatures = [3]c.b3TriangleFeature{ c.b3_featureVertex1, c.b3_featureVertex2, c.b3_featureVertex3 };
    const edgeFeatures = [3]c.b3TriangleFeature{ c.b3_featureEdge1, c.b3_featureEdge2, c.b3_featureEdge3 };

    // If the hull overlaps this triangle then determine if a deepest point is close to a vertex.
    if (minSeparation < 0.0) {
        for (0..3) |i| {
            if ((vertexMask & bit(i)) == 0) {
                continue;
            }

            if (admitsVertexNormal(shape, triangleIndex, vertices, i, meshToLocal, normal)) {
                // This vertex tentatively accepts the normal.
                nearFeature.* = vertexFeatures[i];
                return .admit;
            }
        }
    }

    if (onFace) {
        // A tilted hull face over the triangle interior, the triangle face owns the normal.
        return .snap;
    }

    base.assert(edgeMask != 0 or vertexMask != 0);

    var feature: c.b3TriangleFeature = c.b3_featureNone;
    var edges = [2]usize{ 0, 0 };
    var edgeCount: usize = 0;

    // Is the contact point close to only one vertex?
    if (edgeMask == 0 and vertexMask != 0 and (vertexMask & (vertexMask - 1)) == 0) {
        const vertex: usize = if (vertexMask == 1) 0 else if (vertexMask == 2) 1 else 2;
        feature = vertexFeatures[vertex];
        edges = .{ vertex, if (vertex > 0) vertex - 1 else 2 };
        edgeCount = 2;
    } else {
        // Is the contact point close to an edge
        for (0..3) |i| {
            const next = if (i < 2) i + 1 else 0;
            const edgeBit = bit(i);
            const vertexBits = bit(i) | bit(next);

            // Is this edge and its vertices a subset? One mask can be zero and always a subset.
            if (isSubset(edgeMask, edgeBit) and isSubset(vertexMask, vertexBits)) {
                feature = edgeFeatures[i];
                edges[0] = i;
                edgeCount = 1;
                break;
            }
        }
    }

    if (feature == c.b3_featureNone) {
        return .snap;
    }

    for (edges[0..edgeCount]) |edgeIndex| {
        const vertex = vertices[edgeIndex];
        const edge = c.b3Normalize(c.b3Sub(vertices[if (edgeIndex < 2) edgeIndex + 1 else 0], vertex));
        const inwardTangent = c.b3Cross(triangleNormal, edge);

        // An edge or vertex normal cone tilts outward from the triangle and an edge cone is perpendicular to the
        // edge, a hull face normal need be neither.
        if (c.b3Dot(normal, inwardTangent) > tolerance) {
            return .snap;
        }

        if (edgeCount == 1 and c.b3AbsFloat(c.b3Dot(normal, edge)) > tolerance) {
            return .snap;
        }
    }

    nearFeature.* = feature;

    // Never skip a hull face, its normal can miss the whole vertex cone so every triangle would
    // skip, the face contact is empty when the hull is off this triangle.
    var ownerEdge: ?usize = null;
    const result = testNeighbors(shape, triangleIndex, vertices, meshToLocal, feature, normal, &ownerEdge);
    return if (result == .skip or result == .drop) .snap else result;
}

/// Special handling if a boundary collision drops all points. Rare.
fn collideBoundaryEdge(manifold: *LocalManifold, shapeA: *const c.b3Shape, triangleIndex: c_int, vertices: *const [3]Vec3, meshToLocal: c.b3Matrix3, hull: *const c.b3HullData, speculative: f32) void {
    const slop = linearSlop();

    var input: c.b3DistanceInput = .{};
    input.proxyA = .{ .points = vertices, .count = 3, .radius = 0.0 };
    input.proxyB = .{ .points = c.b3GetHullPoints(hull), .count = hull.vertexCount, .radius = 0.0 };
    input.transform = c.b3Transform_identity;
    input.useRadii = false;
    var simplexCache: c.b3SimplexCache = .{};
    const output = c.b3ShapeDistance(&input, &simplexCache, null, 0);

    if (output.distance < overlapSlop() or output.distance > speculative) {
        return;
    }

    const tolerance = 0.01 * slop;
    var feature: c.b3TriangleFeature = c.b3_featureNone;
    var onBoundary = false;
    const vertexFeatures = [3]c.b3TriangleFeature{ c.b3_featureVertex1, c.b3_featureVertex2, c.b3_featureVertex3 };
    const edgeFeatures = [3]c.b3TriangleFeature{ c.b3_featureEdge1, c.b3_featureEdge2, c.b3_featureEdge3 };
    for (0..3) |i| {
        const a = vertices[i];
        const e = c.b3Sub(vertices[if (i < 2) i + 1 else 0], a);
        const t = c.b3ClampFloat(c.b3Dot(c.b3Sub(output.pointA, a), e) / c.b3LengthSquared(e), 0.0, 1.0);
        const closest = c.b3MulAdd(a, t, e);
        if (c.b3DistanceSquared(closest, output.pointA) >= tolerance * tolerance) {
            continue;
        }

        var neighborNormal: Vec3 = undefined;
        onBoundary = onBoundary or !c.b3GetNeighborNormal(shapeA, triangleIndex, @intCast(i), &neighborNormal);

        if (c.b3DistanceSquared(a, output.pointA) < tolerance * tolerance) {
            feature = vertexFeatures[i];
        } else if (c.b3DistanceSquared(c.b3Add(a, e), output.pointA) < tolerance * tolerance) {
            feature = vertexFeatures[if (i < 2) i + 1 else 0];
        } else if (feature == c.b3_featureNone) {
            feature = edgeFeatures[i];
        }
    }

    if (!onBoundary or feature == c.b3_featureNone) {
        return;
    }

    var ownerEdge: ?usize = null;
    if (testNeighbors(shapeA, triangleIndex, vertices, meshToLocal, feature, output.normal, &ownerEdge) != .admit) {
        return;
    }

    const point = &manifold.points[0];
    point.point = c.b3Lerp(output.pointA, output.pointB, 0.5);
    point.separation = output.distance;
    point.pair = c.b3MakeFeaturePair(c.b3_featureShapeA, @intCast(feature), c.b3_featureShapeA, @intCast(feature));
    manifold.normal = output.normal;
    manifold.pointCount = 1;
    manifold.feature = feature;
}

/// Collides shapeB with the cached triangles of shapeA and returns the reduced clusters, in arena memory.
fn collideMeshTriangles(shapeA: *const c.b3Shape, shapeB: *const c.b3Shape, transformAtoB: c.b3Transform, triangleCaches: []c.b3TriangleCache, enableSpeculative: bool, handleGhosts: bool, isFast: bool, manifoldCapacity: c_int, context: ?*c.b3TaskContext, arena: *c.b3Arena) []Cluster {
    const triangleCount = triangleCaches.len;

    // Collide with triangles and build manifolds
    const acceptedManifolds = bump(*LocalManifold, arena, triangleCount);
    var acceptedManifoldCount: usize = 0;

    const relativeMatrix = c.b3MakeMatrixFromQuat(transformAtoB.q);
    const slop = linearSlop();

    // This should push apart shapes after a time of impact event.
    // In the past I've called this `polygon skin`, but PhysX and Unreal
    // call it `rest offset` which seems appropriate in this case.
    // It leads to a small visual gap but seems to improve the quality of mesh
    // collision, especially for hull versus mesh.
    const restOffset = meshRestOffset();

    const hullB: ?*const c.b3HullData = if (shapeB.type == c.b3_hullShape) shapeB.unnamed_0.hull else null;
    const hullSpeculativeDistance = if (enableSpeculative) speculativeDistance() else restOffset;
    const hullMargin: Vec3 = .{ .x = hullSpeculativeDistance, .y = hullSpeculativeDistance, .z = hullSpeculativeDistance };

    const survivorIndices = bump(c_int, arena, triangleCount);
    const survivorVertices = bump(Vec3, arena, 3 * triangleCount);
    var survivorCount: usize = 0;

    var meshTriangles: [*c]const c.b3MeshTriangle = null;
    var meshVertices: [*c]const Vec3 = null;
    var meshScale = c.b3Vec3_one;
    var meshFlipped = false;
    var unitScale = true;
    if (shapeA.type == c.b3_meshShape) {
        meshTriangles = c.b3GetMeshTriangles(shapeA.unnamed_0.mesh.data);
        meshVertices = c.b3GetMeshVertices(shapeA.unnamed_0.mesh.data);
        meshScale = shapeA.unnamed_0.mesh.scale;
        meshFlipped = meshScale.x * meshScale.y * meshScale.z < 0.0;
        unitScale = meshScale.x == 1.0 and meshScale.y == 1.0 and meshScale.z == 1.0;
    }

    const cxx = c.b3SplatW4(relativeMatrix.cx.x);
    const cxy = c.b3SplatW4(relativeMatrix.cx.y);
    const cxz = c.b3SplatW4(relativeMatrix.cx.z);
    const cyx = c.b3SplatW4(relativeMatrix.cy.x);
    const cyy = c.b3SplatW4(relativeMatrix.cy.y);
    const cyz = c.b3SplatW4(relativeMatrix.cy.z);
    const czx = c.b3SplatW4(relativeMatrix.cz.x);
    const czy = c.b3SplatW4(relativeMatrix.cz.y);
    const czz = c.b3SplatW4(relativeMatrix.cz.z);
    const px = c.b3SplatW4(transformAtoB.p.x);
    const py = c.b3SplatW4(transformAtoB.p.y);
    const pz = c.b3SplatW4(transformAtoB.p.z);

    const marginW = c.b3SplatW4(hullMargin.x);
    const hullBounds: c.b3AABB = if (hullB) |hull| hull.aabb else .{};
    const hullLowerX = c.b3SplatW4(hullBounds.lowerBound.x);
    const hullLowerY = c.b3SplatW4(hullBounds.lowerBound.y);
    const hullLowerZ = c.b3SplatW4(hullBounds.lowerBound.z);
    const hullUpperX = c.b3SplatW4(hullBounds.upperBound.x);
    const hullUpperY = c.b3SplatW4(hullBounds.upperBound.y);
    const hullUpperZ = c.b3SplatW4(hullBounds.upperBound.z);

    var baseIndex: usize = 0;
    while (baseIndex < triangleCount) : (baseIndex += 4) {
        const laneCount = @min(4, triangleCount - baseIndex);

        var lanes: [3][4]Vec3 = undefined;
        for (0..4) |lane| {
            const index = baseIndex + @min(lane, laneCount - 1);
            const triangleIndex = triangleCaches[index].triangleIndex;

            if (meshVertices != null) {
                const meshTriangle = meshTriangles[@intCast(triangleIndex)];
                var v1 = meshVertices[@intCast(meshTriangle.index1)];
                var v2 = meshVertices[@intCast(if (meshFlipped) meshTriangle.index3 else meshTriangle.index2)];
                var v3 = meshVertices[@intCast(if (meshFlipped) meshTriangle.index2 else meshTriangle.index3)];

                // This bool gets predicted, so worth it.
                if (!unitScale) {
                    v1 = c.b3Mul(meshScale, v1);
                    v2 = c.b3Mul(meshScale, v2);
                    v3 = c.b3Mul(meshScale, v3);
                }

                lanes[0][lane] = v1;
                lanes[1][lane] = v2;
                lanes[2][lane] = v3;
            } else {
                base.assert(shapeA.type == c.b3_heightShape);
                const triangle = c.b3GetHeightFieldTriangle(shapeA.unnamed_0.heightField, triangleIndex);
                lanes[0][lane] = triangle.vertices[0];
                lanes[1][lane] = triangle.vertices[1];
                lanes[2][lane] = triangle.vertices[2];
            }
        }

        // Transform triangle into the shape frame
        var vx: [3]c.b3FloatW4 = undefined;
        var vy: [3]c.b3FloatW4 = undefined;
        var vz: [3]c.b3FloatW4 = undefined;
        for (0..3) |k| {
            const ax = setW4(lanes[k][0].x, lanes[k][1].x, lanes[k][2].x, lanes[k][3].x);
            const ay = setW4(lanes[k][0].y, lanes[k][1].y, lanes[k][2].y, lanes[k][3].y);
            const az = setW4(lanes[k][0].z, lanes[k][1].z, lanes[k][2].z, lanes[k][3].z);

            vx[k] = c.b3AddW4(c.b3AddW4(c.b3AddW4(c.b3MulW4(cxx, ax), c.b3MulW4(cyx, ay)), c.b3MulW4(czx, az)), px);
            vy[k] = c.b3AddW4(c.b3AddW4(c.b3AddW4(c.b3MulW4(cxy, ax), c.b3MulW4(cyy, ay)), c.b3MulW4(czy, az)), py);
            vz[k] = c.b3AddW4(c.b3AddW4(c.b3AddW4(c.b3MulW4(cxz, ax), c.b3MulW4(cyz, ay)), c.b3MulW4(czz, az)), pz);
        }

        var keepMask: u32 = (@as(u32, 1) << @intCast(laneCount)) - 1;
        if (hullB != null) {
            const lowerX = c.b3SubW4(minW4(vx[0], minW4(vx[1], vx[2])), marginW);
            const lowerY = c.b3SubW4(minW4(vy[0], minW4(vy[1], vy[2])), marginW);
            const lowerZ = c.b3SubW4(minW4(vz[0], minW4(vz[1], vz[2])), marginW);
            const upperX = c.b3AddW4(maxW4(vx[0], maxW4(vx[1], vx[2])), marginW);
            const upperY = c.b3AddW4(maxW4(vy[0], maxW4(vy[1], vy[2])), marginW);
            const upperZ = c.b3AddW4(maxW4(vz[0], maxW4(vz[1], vz[2])), marginW);

            // b3MoveMaskW4 of the b3OrW4 of the compares: lane i is bit i.
            var separated = lessThanMask(upperX, hullLowerX) | greaterThanMask(lowerX, hullUpperX);
            separated |= lessThanMask(upperY, hullLowerY) | greaterThanMask(lowerY, hullUpperY);
            separated |= lessThanMask(upperZ, hullLowerZ) | greaterThanMask(lowerZ, hullUpperZ);

            var cullMask = keepMask & separated;
            keepMask &= ~cullMask;

            while (cullMask != 0) {
                const lane = @ctz(cullMask);
                cullMask &= cullMask - 1;
                triangleCaches[baseIndex + lane].cache.satCache = .{};
            }
        }

        if (keepMask == 0) {
            continue;
        }

        // b3StoreW4: a vector coerces to its array.
        const x = [3][4]f32{ vx[0], vx[1], vx[2] };
        const y = [3][4]f32{ vy[0], vy[1], vy[2] };
        const z = [3][4]f32{ vz[0], vz[1], vz[2] };

        while (keepMask != 0) {
            const lane = @ctz(keepMask);
            keepMask &= keepMask - 1;

            const survivor = survivorVertices[3 * survivorCount ..][0..3];
            survivor[0] = .{ .x = x[0][lane], .y = y[0][lane], .z = z[0][lane] };
            survivor[1] = .{ .x = x[1][lane], .y = y[1][lane], .z = z[1][lane] };
            survivor[2] = .{ .x = x[2][lane], .y = y[2][lane], .z = z[2][lane] };
            survivorIndices[survivorCount] = @intCast(baseIndex + lane);
            survivorCount += 1;
        }
    }

    if (survivorCount == 0) {
        return &.{};
    }

    // Make room for clip points. Additional capacity for a heavy clip.
    const pointBufferCapacity = max_points_per_triangle * survivorCount + @as(usize, 2 * c.B3_MAX_CLIP_POINTS);

    const pointBuffer = bump(LocalManifoldPoint, arena, pointBufferCapacity);
    var totalPointCount: usize = 0;

    const manifoldBuffer = bump(LocalManifold, arena, survivorCount);
    var manifoldCount: usize = 0;

    const survivorManifolds = bump(c_int, arena, survivorCount);
    @memset(survivorManifolds, c.B3_NULL_INDEX);

    for (0..survivorCount) |survivorIndex| {
        if (totalPointCount + 3 >= pointBufferCapacity) {
            break;
        }

        const index: usize = @intCast(survivorIndices[survivorIndex]);
        const triangleIndex = triangleCaches[index].triangleIndex;
        const vertices = survivorVertices[3 * survivorIndex ..][0..3];

        const cache = &triangleCaches[index].cache;
        const pointCapacity: c_int = @intCast(pointBufferCapacity - totalPointCount);
        const manifold = &manifoldBuffer[manifoldCount];
        manifold.points = pointBuffer[totalPointCount..].ptr;
        manifold.pointCount = 0;
        manifold.feature = c.b3_featureNone;

        switch (shapeB.type) {
            c.b3_capsuleShape => c.b3CollideTriangleAndCapsule(manifold, pointCapacity, vertices, &shapeB.unnamed_0.capsule, &cache.simplexCache),

            c.b3_hullShape => {
                // Cached edge contact is dangerous at high speed because the hull can rotate around
                // the edge and tunnel through the triangle.
                if (isFast and cache.satCache.type == c.b3_edgePairAxis) {
                    cache.satCache = .{};
                }

                c.b3CollideTriangleAndHull(manifold, pointCapacity, vertices[0], vertices[1], vertices[2], hullB, &cache.satCache, enableSpeculative);
                if (context) |ctx| {
                    ctx.satCallCount += 1;
                    ctx.satCacheHitCount += cache.satCache.hit;
                }
            },

            c.b3_sphereShape => c.b3CollideTriangleAndSphere(manifold, pointCapacity, vertices, &shapeB.unnamed_0.sphere),

            else => {
                base.assert(false);
                return &.{};
            },
        }

        var nearFeature = manifold.feature;
        var result: NeighborResult = .admit;
        var ownerEdge: ?usize = null;
        var meshFlags: u8 = if (manifold.feature == c.b3_featureHullFace) c.b3_meshContactHullFace else 0;
        if (handleGhosts and manifold.pointCount > 0 and manifold.feature != c.b3_featureTriangleFace) {
            if (manifold.feature == c.b3_featureHullFace) {
                result = testHullFaceNeighbors(shapeA, triangleIndex, vertices, relativeMatrix, manifold, &nearFeature);
            } else {
                result = testNeighbors(shapeA, triangleIndex, vertices, relativeMatrix, manifold.feature, manifold.normal, &ownerEdge);
            }

            // Check deep overlap before skipping.
            if (result == .skip) {
                const deep = for (localPoints(manifold)) |point| {
                    if (point.separation < -2.0 * slop) break true;
                } else false;

                if (deep) {
                    meshFlags |= c.b3_meshContactDeep;

                    // Handle deep overlap.
                    if (shapeB.type == c.b3_sphereShape) {
                        // No way to snap a deep sphere normal.
                        var neighborNormal: Vec3 = undefined;
                        if (ownerEdge) |edge| {
                            if (c.b3GetNeighborNormal(shapeA, triangleIndex, @intCast(edge), &neighborNormal)) {
                                neighborNormal = c.b3MulMV(relativeMatrix, neighborNormal);
                                const neighborSeparation = c.b3Dot(neighborNormal, c.b3Sub(shapeB.unnamed_0.sphere.center, vertices[edge]));
                                if (neighborSeparation < 0.0) {
                                    // Neighbor would cull, so better keep this one.
                                    result = .admit;
                                }
                            }
                        }
                    } else {
                        // In deep overlap the owning neighbor may apply backside culling. Experiments show that in this
                        // case the neighbor should snap the normal.
                        result = .snap;
                    }
                }
            }

            if (result == .snap) {
                meshFlags |= c.b3_meshContactSnapped;
            }

            var rawSeparation: f32 = flt_max;
            for (localPoints(manifold)) |point| {
                rawSeparation = c.b3MinFloat(rawSeparation, point.separation);
            }

            if (result == .skip or result == .snap or result == .drop) {
                // Skip leaves the normal to the neighbor. A sphere off the face cannot snap.
                manifold.pointCount = 0;
            }

            if (result == .snap and shapeB.type == c.b3_capsuleShape) {
                // Snap clips the segment to the triangle for a face contact. May clip all points.
                const plane = c.b3MakePlaneFromPoints(vertices[0], vertices[1], vertices[2]);
                c.b3BuildTriangleAndCapsuleFaceContact(manifold, vertices, plane, &shapeB.unnamed_0.capsule);
            } else if (result == .snap and shapeB.type == c.b3_hullShape) {
                c.b3BuildTriangleAndHullFaceContact(manifold, pointCapacity, vertices, hullB, &cache.satCache, enableSpeculative);
                if (rawSeparation > 0.0) {
                    collideBoundaryEdge(manifold, shapeA, triangleIndex, vertices, relativeMatrix, hullB.?, hullSpeculativeDistance);
                }
            }
        }

        const manifoldPointCount = manifold.pointCount;

        if (manifoldPointCount > 0) {
            base.assert(manifold.feature != c.b3_featureNone);

            var pointFeature = manifold.feature;
            if (pointFeature == c.b3_featureHullFace and nearFeature != c.b3_featureHullFace and nearFeature != c.b3_featureNone) {
                pointFeature = nearFeature;
            } else if (pointFeature == c.b3_featureHullFace and nearFeature == c.b3_featureNone and result == .admit) {
                pointFeature = c.b3_featureTriangleFace;
            }

            for (localPoints(manifold)) |*point| {
                point.triangleFeature = @intCast(pointFeature);
                point.meshFlags = meshFlags;
            }

            manifold.triangleIndex = triangleIndex;
            manifold.triangleNormal = c.b3MakeNormalFromPoints(vertices[0], vertices[1], vertices[2]);

            survivorManifolds[survivorIndex] = @intCast(manifoldCount);
            manifoldCount += 1;
            totalPointCount += @intCast(manifoldPointCount);
        }
    }

    if (hullB != null and handleGhosts) {
        // Cull triangles fully below the hull face when it rests on a triangle and has a tilted manifold normal. This
        // helps when a box slides across a chamfered channel.
        const tolerance = neighbor_tolerance;
        const cosSquaredTolerance = 1.0 - tolerance * tolerance;
        const resting: ?*const LocalManifold = for (manifoldBuffer[0..manifoldCount]) |*manifold| {
            const cosAngle = c.b3Dot(manifold.normal, manifold.triangleNormal);
            if (manifold.pointCount > 0 and manifold.feature == c.b3_featureHullFace and cosAngle > 0.0 and
                cosAngle * cosAngle >= cosSquaredTolerance)
            {
                break manifold;
            }
        } else null;

        if (resting) |rest| {
            const normal = rest.triangleNormal;
            const hullPoints = c.b3GetHullPoints(hullB);
            var hullBottom: f32 = flt_max;
            for (0..@intCast(hullB.?.vertexCount)) |i| {
                hullBottom = c.b3MinFloat(hullBottom, c.b3Dot(normal, hullPoints[i]));
            }

            var restingSeparation: f32 = flt_max;
            for (localPoints(rest)) |point| {
                restingSeparation = c.b3MinFloat(restingSeparation, point.separation);
            }

            // Padding
            hullBottom = c.b3MinFloat(hullBottom, hullBottom - restingSeparation + 0.25 * slop);

            for (survivorManifolds, 0..) |manifoldIndex, i| {
                if (manifoldIndex == c.B3_NULL_INDEX) {
                    continue;
                }

                const manifold = &manifoldBuffer[@intCast(manifoldIndex)];
                const vertices = survivorVertices[3 * i ..][0..3];
                const cosAngle = c.b3Dot(manifold.normal, normal);
                const height = c.b3MaxFloat(c.b3Dot(normal, vertices[0]), c.b3MaxFloat(c.b3Dot(normal, vertices[1]), c.b3Dot(normal, vertices[2])));
                if ((cosAngle <= 0.0 or cosAngle * cosAngle < cosSquaredTolerance) and height < hullBottom) {
                    manifold.pointCount = 0;
                }
            }
        }
    }

    for (manifoldBuffer[0..manifoldCount]) |*manifold| {
        if (manifold.pointCount > 0) {
            acceptedManifolds[acceptedManifoldCount] = manifold;
            acceptedManifoldCount += 1;
        }
    }

    base.assert(acceptedManifoldCount <= triangleCount);

    if (acceptedManifoldCount == 0) {
        return &.{};
    }

    const accepted = acceptedManifolds[0..acceptedManifoldCount];
    const clusters = bump(Cluster, arena, accepted.len);
    const clusterMemberships = bump(c_int, arena, accepted.len);

    // Cluster tolerance is tighter than the warm starting manifold matching tolerance. These
    // serve different purposes.
    const clusterThreshold: f32 = 0.996;
    var clusterCount: usize = 0;
    var clusterPointCount: usize = 0;
    for (accepted, clusterMemberships) |manifold, *membership| {
        membership.* = c.B3_NULL_INDEX;

        clusterPointCount += @intCast(manifold.pointCount);

        // Cluster based on the triangle normal and contact normal.
        // The first cluster found is accepted because the tolerance is tight.
        // todo consider requiring the triangles to be connect by an edge.
        // todo consider looking for the best cluster instead of the first one within tolerance
        const manifoldNormal = manifold.normal;
        const triangleNormal = manifold.triangleNormal;
        const clusterIndex: ?usize = for (clusters[0..clusterCount], 0..) |cluster, j| {
            const cosManifoldAngle = c.b3Dot(cluster.manifoldNormal, manifoldNormal);
            const cosTriangleAngle = c.b3Dot(cluster.triangleNormal, triangleNormal);
            if (cosManifoldAngle <= clusterThreshold or cosTriangleAngle <= clusterThreshold) {
                continue;
            }

            // Found a cluster
            break j;
        } else null;

        if (clusterIndex) |j| {
            membership.* = @intCast(j);
            clusters[j].pointCapacity += manifold.pointCount;
        } else {
            clusters[clusterCount].manifoldNormal = manifoldNormal;
            clusters[clusterCount].triangleNormal = triangleNormal;
            clusters[clusterCount].pointCapacity = manifold.pointCount;
            membership.* = @intCast(clusterCount);
            clusterCount += 1;
        }
    }

    if (clusterPointCount == 0) {
        return &.{};
    }

    if (clusterCount > manifoldCapacity) {
        const clusterSeparations = bump(f32, arena, clusterCount);
        const clusterRemap = bump(c_int, arena, clusterCount);
        @memset(clusterSeparations, flt_max);
        @memset(clusterRemap, c.B3_NULL_INDEX);

        // Compute cluster separations.
        for (accepted, clusterMemberships) |manifold, membership| {
            const separation = &clusterSeparations[@intCast(membership)];
            for (localPoints(manifold)) |point| {
                separation.* = c.b3MinFloat(separation.*, point.separation);
            }
        }

        var keptCount: usize = 0;

        // If there are 8 or more manifolds then find the best per octant region.
        if (manifoldCapacity >= 8) {
            var octantClusters: [8]?usize = @splat(null);
            for (clusters[0..clusterCount], 0..) |cluster, i| {
                const normal = c.b3InvRotateVector(transformAtoB.q, cluster.manifoldNormal);
                var octant: usize = 0;
                if (normal.x > 0.0) octant |= 1;
                if (normal.y > 0.0) octant |= 2;
                if (normal.z > 0.0) octant |= 4;
                const best = octantClusters[octant];
                if (best == null or clusterSeparations[i] < clusterSeparations[best.?]) {
                    octantClusters[octant] = i;
                }
            }

            for (octantClusters) |octantCluster| {
                if (octantCluster) |i| {
                    // This cluster wins the octant.
                    clusterRemap[i] = 0;
                    keptCount += 1;
                }
            }
        }

        // If the octant culling left some capacity then find the deepest remaining clusters.
        while (keptCount < manifoldCapacity) {
            var best: ?usize = null;
            for (0..clusterCount) |i| {
                if (clusterRemap[i] != c.B3_NULL_INDEX) {
                    continue;
                }

                if (best == null or clusterSeparations[i] < clusterSeparations[best.?]) {
                    best = i;
                }
            }

            // Always found: keptCount < manifoldCapacity < clusterCount.
            base.assert(best != null);

            // This cluster wins the separation test.
            clusterRemap[best.?] = 0;
            keptCount += 1;
        }

        // Remap the winning clusters.
        keptCount = 0;
        for (0..clusterCount) |i| {
            if (clusterRemap[i] != c.B3_NULL_INDEX) {
                clusters[keptCount] = clusters[i];
                clusterRemap[i] = @intCast(keptCount);
                keptCount += 1;
            }
        }

        for (clusterMemberships) |*membership| {
            membership.* = clusterRemap[@intCast(membership.*)];
        }

        clusterCount = keptCount;
    }

    // Setup clusters
    const clusterPoints = bump(LocalManifoldPoint, arena, clusterPointCount);
    var pointOffset: usize = 0;

    for (clusters[0..clusterCount]) |*cluster| {
        cluster.points = clusterPoints[pointOffset..].ptr;
        cluster.pointCount = 0;
        pointOffset += @intCast(cluster.pointCapacity);
    }

    // Populate clusters
    for (accepted, clusterMemberships) |am, clusterIndex| {
        if (clusterIndex == c.B3_NULL_INDEX) {
            continue;
        }

        base.assert(0 <= clusterIndex and clusterIndex < clusterCount);

        const cm = &clusters[@intCast(clusterIndex)];
        for (localPoints(am)) |ap| {
            base.assert(cm.pointCount < cm.pointCapacity);
            // Every field of the point, with the manifold's triangle.
            const cp = &cm.points[@intCast(cm.pointCount)];
            cp.* = ap;
            cp.triangleIndex = am.triangleIndex;
            cm.pointCount += 1;
        }
    }

    // Simplify clusters
    for (clusters[0..clusterCount]) |*cm| {
        base.assert(cm.pointCount == cm.pointCapacity);
        const reducedCount = reduceCluster(cm.points[0..@intCast(cm.pointCount)], cm.triangleNormal, arena.*);
        cm.pointCount = @intCast(reducedCount);
    }

    return clusters[0..clusterCount];
}

pub export fn b3ComputeMeshManifolds(world: *c.b3World, workerIndex: c_int, contact: *c.b3Contact, shapeA: *const c.b3Shape, materialMap: [*c]const u16, transformA: *const c.b3WorldTransform, shapeB: *const c.b3Shape, transformB: *const c.b3WorldTransform, isFast: bool, parentArena: *const c.b3Arena) bool {
    const xfA = transformA.*;
    const xfB = transformB.*;

    // Local copy so the allocations are released on return
    var arena = parentArena.*;

    base.assert(shapeA.type == c.b3_meshShape or shapeA.type == c.b3_heightShape);
    const context = array.get(&world.taskContexts, workerIndex);

    refreshCache(contact, shapeA, xfA, &shapeB.aabb, arena);

    const meshContact = &contact.unnamed_0.meshContact;
    const transformAtoB = c.b3InvMulWorldTransforms(xfB, xfA);
    const enableSpeculative = (contact.flags & c.b3_enableSpeculativePoints) != 0;
    const handleGhosts = true; // B3_FORCE_GHOST_COLLISIONS == 0

    const clusters = collideMeshTriangles(shapeA, shapeB, transformAtoB, triangleCacheSlice(meshContact), enableSpeculative, handleGhosts, isFast, c.B3_MAX_MANIFOLDS, context, &arena);

    if (clusters.len == 0) {
        // Avoid the call in the common case of no manifold. This path is hot for non-touching contacts.
        if (contact.manifoldCount > 0) {
            c.b3ResizeContactManifolds(world, contact, 0);
        }
        return false;
    }

    const restOffset = meshRestOffset();

    // Make a temporary copy of previous manifolds
    const oldManifoldCount: usize = @intCast(contact.manifoldCount);
    base.assert(oldManifoldCount <= c.B3_MAX_MANIFOLDS);
    var oldManifolds: [c.B3_MAX_MANIFOLDS]c.b3Manifold = undefined;
    if (oldManifoldCount > 0) {
        @memcpy(oldManifolds[0..oldManifoldCount], contact.manifolds[0..oldManifoldCount]);
    }

    // Resize and zero manifolds
    c.b3ResizeContactManifolds(world, contact, @intCast(clusters.len));
    const manifolds = contact.manifolds[0..clusters.len];

    var consumed: [c.B3_MAX_MANIFOLDS]bool = @splat(false);

    const matrixB = c.b3MakeMatrixFromQuat(xfB.q);
    const offsetA = c.b3SubPos(xfB.p, xfA.p);

    const normalMatchTolerance: f32 = 0.995;
    for (clusters, manifolds) |*cm, *manifold| {
        const pointCount: usize = @intCast(cm.pointCount);
        base.assert(0 < pointCount and pointCount <= c.B3_MAX_MANIFOLD_POINTS);

        manifold.pointCount = cm.pointCount;
        manifold.normal = c.b3MulMV(matrixB, cm.manifoldNormal);

        const clusterNormal = c.b3MulMV(matrixB, cm.manifoldNormal);
        var bestDot = normalMatchTolerance;
        var bestIndex: ?usize = null;

        for (oldManifolds[0..oldManifoldCount], consumed[0..oldManifoldCount], 0..) |*old, used, j| {
            if (used) {
                continue;
            }

            const dot = c.b3Dot(old.normal, clusterNormal);
            if (dot > bestDot) {
                bestIndex = j;
                bestDot = dot;
            }
        }

        var matchedManifold: ?*c.b3Manifold = null;
        if (bestIndex) |j| {
            const matched = &oldManifolds[j];
            manifold.frictionImpulse = matched.frictionImpulse;
            manifold.rollingImpulse = matched.rollingImpulse;
            manifold.twistImpulse = matched.twistImpulse;
            consumed[j] = true;
            matchedManifold = matched;
        }

        for (cm.points[0..pointCount], manifold.points[0..pointCount]) |*source, *target| {
            // Contact points are computed in frame B
            target.anchorB = c.b3MulMV(matrixB, source.point);
            target.anchorA = c.b3Add(target.anchorB, offsetA);
            target.separation = source.separation - restOffset;
            target.featureId = c.b3MakeFeatureId(source.pair);
            target.triangleIndex = source.triangleIndex;
            target.triangleFeature = source.triangleFeature;
            target.meshFlags = source.meshFlags;

            // Preserve normal impulse if possible
            if (matchedManifold) |matched| {
                for (matched.points[0..@intCast(matched.pointCount)]) |*oldPt| {
                    if (target.featureId == oldPt.featureId and target.triangleIndex == oldPt.triangleIndex) {
                        target.normalImpulse = oldPt.normalImpulse;
                        target.persisted = true;

                        // claimed
                        oldPt.triangleIndex = c.B3_NULL_INDEX;
                        break;
                    }
                }
            }
        }
    }

    const materialsA = shapeMaterials(shapeA);
    const materialB = shapeMaterials(shapeB);
    var tangentVelocityA = c.b3Vec3_zero;

    // Update friction and restitution if the mesh has per triangle material
    if (shapeA.materialCount > 0) {
        var friction: f32 = 0.0;
        var restitution: f32 = 0.0;
        var sampleCount: f32 = 0.0;

        const materialIndices = if (shapeA.type == c.b3_meshShape)
            c.b3GetMeshMaterialIndices(shapeA.unnamed_0.mesh.data)
        else
            c.b3GetHeightFieldMaterialIndices(shapeA.unnamed_0.heightField);

        for (manifolds) |*manifold| {
            for (manifold.points[0..@intCast(manifold.pointCount)]) |*point| {
                const triangleIndex = point.triangleIndex;
                var materialIndex: c_int = undefined;
                if (shapeA.type == c.b3_meshShape) {
                    materialIndex = materialIndices[@intCast(triangleIndex)];

                    if (materialMap != null) {
                        materialIndex = materialMap[@intCast(materialIndex)];
                    }
                } else {
                    materialIndex = materialIndices[@intCast(triangleIndex >> 1)];
                }

                materialIndex = c.b3ClampInt(materialIndex, 0, shapeA.materialCount - 1);
                const material = materialsA[@intCast(materialIndex)];
                friction += world.frictionCallback.?(material.friction, material.userMaterialId, materialB[0].friction, materialB[0].userMaterialId);
                restitution += world.restitutionCallback.?(material.restitution, material.userMaterialId, materialB[0].restitution, materialB[0].userMaterialId);

                tangentVelocityA = c.b3Add(tangentVelocityA, material.tangentVelocity);

                sampleCount += 1.0;
            }
        }

        if (sampleCount > 0.0) {
            const invCount = 1.0 / sampleCount;
            contact.friction = invCount * friction;
            contact.restitution = invCount * restitution;
            tangentVelocityA = c.b3MulSV(invCount, tangentVelocityA);
        }

        base.assert(c.b3IsValidFloat(contact.friction) and contact.friction >= 0.0);
        base.assert(c.b3IsValidFloat(contact.restitution) and contact.restitution >= 0.0);
    } else {
        // Keep these updated in case the values on the shapes are modified
        contact.friction = world.frictionCallback.?(materialsA[0].friction, materialsA[0].userMaterialId, materialB[0].friction, materialB[0].userMaterialId);
        contact.restitution = world.restitutionCallback.?(materialsA[0].restitution, materialsA[0].userMaterialId, materialB[0].restitution, materialB[0].userMaterialId);
        tangentVelocityA = materialsA[0].tangentVelocity;
    }

    tangentVelocityA = c.b3RotateVector(xfA.q, tangentVelocityA);

    var radiusB: f32 = 0.0;
    if (shapeB.type == c.b3_sphereShape) {
        radiusB = shapeB.unnamed_0.sphere.radius;
    } else if (shapeB.type == c.b3_capsuleShape) {
        radiusB = shapeB.unnamed_0.capsule.radius;
    } else if (shapeB.type == c.b3_hullShape) {
        radiusB = shapeB.unnamed_0.hull.*.innerRadius;
    }

    contact.rollingResistance = materialB[0].rollingResistance * radiusB;

    const tangentVelocityB = c.b3RotateVector(xfB.q, materialB[0].tangentVelocity);
    contact.tangentVelocity = c.b3Sub(tangentVelocityA, tangentVelocityB);
    return true;
}

/// Mesh collision testing interface.
fn collideMeshAndShape(manifolds: [*]c.b3Manifold, capacity: c_int, mesh: *const c.b3Mesh, shapeB: *const c.b3Shape, localBounds: c.b3AABB, transformBtoA: c.b3Transform, enableSpeculative: bool, handleGhosts: bool) c_int {
    if (capacity <= 0) {
        return 0;
    }

    var meshShape: c.b3Shape = .{ .type = c.b3_meshShape };
    meshShape.unnamed_0.mesh = mesh.*;

    var arena = c.b3CreateArena(64 * 1024);

    const margin = speculativeDistance();
    const extension: Vec3 = .{ .x = margin, .y = margin, .z = margin };
    const shapeBounds = c.b3AABB_Transform(transformBtoA, localBounds);
    const queryBounds: c.b3AABB = .{
        .lowerBound = c.b3Sub(shapeBounds.lowerBound, extension),
        .upperBound = c.b3Add(shapeBounds.upperBound, extension),
    };

    var query = TriangleQuery.init(&arena);
    c.b3QueryMesh(mesh, queryBounds, &collectTriangleIndex, &query);

    const triangleIndices = query.found();
    const triangleCaches = bump(c.b3TriangleCache, &arena, triangleIndices.len);
    for (triangleCaches, triangleIndices) |*cache, triangleIndex| {
        cache.* = .{ .triangleIndex = triangleIndex };
    }

    const transformAtoB = c.b3InvertTransform(transformBtoA);

    const manifoldCapacity = c.b3MinInt(capacity, c.B3_MAX_MANIFOLDS);
    const clusters = collideMeshTriangles(&meshShape, shapeB, transformAtoB, triangleCaches, enableSpeculative, handleGhosts, false, manifoldCapacity, null, &arena);

    const count = @min(clusters.len, @as(usize, @intCast(capacity)));
    const matrixB = c.b3MakeMatrixFromQuat(transformBtoA.q);
    const restOffset = meshRestOffset();

    for (clusters[0..count], manifolds[0..count]) |*cluster, *manifold| {
        manifold.* = .{};
        manifold.normal = c.b3MulMV(matrixB, cluster.manifoldNormal);
        manifold.pointCount = cluster.pointCount;

        const pointCount: usize = @intCast(cluster.pointCount);
        for (cluster.points[0..pointCount], manifold.points[0..pointCount]) |*source, *target| {
            target.anchorB = c.b3MulMV(matrixB, source.point);
            target.anchorA = c.b3Add(target.anchorB, transformBtoA.p);
            target.separation = source.separation - restOffset;
            target.featureId = c.b3MakeFeatureId(source.pair);
            target.triangleIndex = source.triangleIndex;
            target.triangleFeature = source.triangleFeature;
            target.meshFlags = source.meshFlags;
        }
    }

    c.b3DestroyArena(&arena);
    return @intCast(count);
}

pub export fn b3CollideMeshAndHull(manifolds: [*]c.b3Manifold, capacity: c_int, mesh: *const c.b3Mesh, hull: *const c.b3HullData, transformBtoA: c.b3Transform, enableSpeculative: bool, handleGhosts: bool) c_int {
    var hullShape: c.b3Shape = .{ .type = c.b3_hullShape };
    hullShape.unnamed_0.hull = hull;

    return collideMeshAndShape(manifolds, capacity, mesh, &hullShape, hull.aabb, transformBtoA, enableSpeculative, handleGhosts);
}

pub export fn b3CollideMeshAndSphere(manifolds: [*]c.b3Manifold, capacity: c_int, mesh: *const c.b3Mesh, sphere: *const c.b3Sphere, transformBtoA: c.b3Transform, enableSpeculative: bool, handleGhosts: bool) c_int {
    var sphereShape: c.b3Shape = .{ .type = c.b3_sphereShape };
    sphereShape.unnamed_0.sphere = sphere.*;

    const extent: Vec3 = .{ .x = sphere.radius, .y = sphere.radius, .z = sphere.radius };
    const bounds: c.b3AABB = .{ .lowerBound = c.b3Sub(sphere.center, extent), .upperBound = c.b3Add(sphere.center, extent) };
    return collideMeshAndShape(manifolds, capacity, mesh, &sphereShape, bounds, transformBtoA, enableSpeculative, handleGhosts);
}
