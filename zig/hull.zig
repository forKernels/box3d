//! Port of src/hull.c, with the b3HullMap that hull.h declares (HEADER_MODE)
//! and hull.c defines (IMPLEMENTATION_MODE), via zig/verstable.zig.
// Dirk Gregorius contributed portions of this code
const std = @import("std");
const build_options = @import("build_options");
const base = @import("base.zig");
const verstable = @import("verstable.zig");
const c = base.c;
const Vec3 = c.b3Vec3;
const Plane = c.b3Plane;
const Transform = c.b3Transform;
const HullData = c.b3HullData;
const CastOutput = c.b3CastOutput;

const flt_epsilon = std.math.floatEps(f32);
const flt_max = std.math.floatMax(f32);
const flt_min = std.math.floatMin(f32);
const null_index: c_int = c.B3_NULL_INDEX;

/// B3_LINEAR_SLOP and B3_OVERLAP_SLOP: runtime calls in C, so translate-c cannot make them consts.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}
fn overlapSlop() f32 {
    return 0.1 * linearSlop();
}

const axis_x = 0;
const axis_y = 1;
const axis_z = 2;

const mark_visible: c_int = 0;
const mark_delete: c_int = 1;

/// Final hull is index-encoded with uint8_t, so vertex/edge/face counts are capped at 256.
const hull_max_count: c_int = std.math.maxInt(u8) + 1;

// The quickhull pool structs are extern so the single work block has C's layout and size.

const ListNode = extern struct {
    prev: ?*ListNode,
    next: ?*ListNode,
};

const QHVertex = extern struct {
    /// Intrusive list link. First, as in C.
    link: ListNode,

    conflictFace: ?*QHFace,
    position: Vec3,

    /// Index in the finalized hull, stamped during emit. B3_NULL_INDEX until then.
    finalIndex: c_int,
    reachable: bool,
};

const QHHalfEdge = extern struct {
    /// Edge ring (CCW) around the owning face. Not an external list.
    prev: ?*QHHalfEdge,
    next: ?*QHHalfEdge,

    origin: ?*QHVertex,
    face: ?*QHFace,
    twin: ?*QHHalfEdge,

    /// Index in the finalized hull, stamped during emit. B3_NULL_INDEX until then.
    finalIndex: c_int,
};

const QHFace = extern struct {
    /// Intrusive list link. First, as in C.
    link: ListNode,

    edge: ?*QHHalfEdge,

    mark: c_int,
    area: f32,
    plane: Plane,
    centroid: Vec3,
    maxConflictDistance: f32,

    /// Sentinel head for this face's conflict list of QHVertex.
    conflictListHead: QHVertex,

    /// Cached farthest conflict vertex (above Builder.minOutside).
    /// null when no conflict above threshold; maxConflictDistance is then minOutside.
    maxConflict: ?*QHVertex,

    /// Index in the finalized hull, stamped during emit. B3_NULL_INDEX until then.
    finalIndex: c_int,
    flipped: bool,
};

/// One frame of the iterative horizon DFS. Replaces a recursive call to buildHorizon.
const HorizonFrame = extern struct {
    face: *QHFace,
    /// ring termination sentinel
    startEdge: *QHHalfEdge,
    /// next edge to process
    edge: *QHHalfEdge,
    /// false until the first edge of this ring has been processed
    started: bool,
};

/// All working memory for one hull build, carved from a single b3Alloc block.
/// Zeroed like C's memset except the pool pointers, which initBuilder sets.
const Builder = struct {
    tolerance: f32 = 0,
    minRadius: f32 = 0,
    minOutside: f32 = 0,

    interiorPoint: Vec3 = .{},

    // List sentinels. Only the link is meaningful; other fields are unused.
    orphanedList: QHVertex = std.mem.zeroes(QHVertex),
    vertexList: QHVertex = std.mem.zeroes(QHVertex),
    faceList: QHFace = std.mem.zeroes(QHFace),

    // Bump-allocated pools with pointer-based free lists for faces and edges.
    vertexBase: [*]QHVertex,
    vertexCapacity: c_int,
    vertexCount: c_int = 0,

    edgeBase: [*]QHHalfEdge,
    edgeCapacity: c_int,
    edgeCount: c_int = 0,

    /// LIFO free list. Built with edge.next.
    edgeFreeHead: ?*QHHalfEdge = null,

    faceBase: [*]QHFace,
    faceCapacity: c_int,
    faceCount: c_int = 0,

    /// LIFO free list. Built with face.link.next.
    faceFreeHead: ?*QHFace = null,

    // Reusable scratch buffers.
    horizon: [*]*QHHalfEdge,
    horizonCapacity: c_int,
    horizonCount: c_int = 0,

    cone: [*]*QHFace,
    coneCapacity: c_int,
    coneCount: c_int = 0,

    mergedFaces: [*]*QHFace,
    mergedFacesCapacity: c_int,
    mergedFacesCount: c_int = 0,

    /// DFS stack used by the iterative buildHorizon. Depth bounded by live faces.
    horizonStack: [*]HorizonFrame,
    horizonStackCapacity: c_int,

    // Final counts of the constructed hull (vertexList / faceList / half-edges around faces).
    finalVertexCount: c_int = 0,
    finalHalfEdgeCount: c_int = 0,
    finalFaceCount: c_int = 0,

    failed: bool = false,
};

fn vertexOf(node: *ListNode) *QHVertex {
    return @fieldParentPtr("link", node);
}

fn faceOf(node: *ListNode) *QHFace {
    return @fieldParentPtr("link", node);
}

fn listInit(head: *ListNode) void {
    head.prev = head;
    head.next = head;
}

fn listEmpty(head: *const ListNode) bool {
    return head.next == head;
}

fn listContains(node: *const ListNode) bool {
    return node.prev != null and node.next != null;
}

/// Insert node before `where`.
fn listInsert(node: *ListNode, where: *ListNode) void {
    base.assert(!listContains(node) and listContains(where));

    node.prev = where.prev;
    node.next = where;

    node.prev.?.next = node;
    node.next.?.prev = node;
}

fn listRemove(node: *ListNode) void {
    base.assert(listContains(node));

    node.prev.?.next = node.next;
    node.next.?.prev = node.prev;

    node.prev = null;
    node.next = null;
}

fn listPushBack(head: *ListNode, node: *ListNode) void {
    listInsert(node, head.prev.?);
}

fn newVertex(b: *Builder, position: Vec3) *QHVertex {
    base.assert(b.vertexCount < b.vertexCapacity);
    const vertex = &b.vertexBase[@intCast(b.vertexCount)];
    b.vertexCount += 1;

    vertex.link.prev = null;
    vertex.link.next = null;
    vertex.conflictFace = null;
    vertex.position = position;
    vertex.finalIndex = null_index;
    vertex.reachable = false;

    return vertex;
}

fn newEdge(b: *Builder) *QHHalfEdge {
    var edge: *QHHalfEdge = undefined;
    if (b.edgeFreeHead) |head| {
        edge = head;
        b.edgeFreeHead = edge.next;
    } else {
        base.assert(b.edgeCount < b.edgeCapacity);
        edge = &b.edgeBase[@intCast(b.edgeCount)];
        b.edgeCount += 1;
    }
    // All other fields (prev/next/origin/face/twin) are written by newFace immediately after.
    edge.finalIndex = null_index;
    return edge;
}

fn retireEdge(b: *Builder, edge: *QHHalfEdge) void {
    edge.next = b.edgeFreeHead;
    b.edgeFreeHead = edge;
}

fn newFace(b: *Builder, v1: *QHVertex, v2: *QHVertex, v3: *QHVertex) *QHFace {
    var face: *QHFace = undefined;
    if (b.faceFreeHead) |head| {
        face = head;
        // link.next was used as free-list pointer; recover next head before we clobber.
        b.faceFreeHead = if (face.link.next) |next| faceOf(next) else null;
    } else {
        base.assert(b.faceCount < b.faceCapacity);
        face = &b.faceBase[@intCast(b.faceCount)];
        b.faceCount += 1;
    }

    // link.prev: null on retired faces (cleared by remove); null here so pushBack's
    // !listContains assert holds for fresh bump slots too.
    // link.next: was the free-list pointer on reused slots, now stale; pushBack overwrites.
    face.link.prev = null;
    face.link.next = null;
    face.maxConflict = null;
    face.maxConflictDistance = 0.0;
    face.finalIndex = null_index;

    const edge1 = newEdge(b);
    const edge2 = newEdge(b);
    const edge3 = newEdge(b);

    const p1 = v1.position;
    const p2 = v2.position;
    const p3 = v3.position;

    var plane: Plane = undefined;
    plane.normal = c.b3Cross(c.b3Sub(p2, p1), c.b3Sub(p3, p1));
    var length: f32 = undefined;
    plane.normal = c.b3GetLengthAndNormalize(&length, plane.normal);
    plane.offset = c.b3Dot(plane.normal, p1);

    const area = 0.5 * length;

    face.edge = edge1;
    face.mark = mark_visible;
    face.area = area;
    face.centroid = c.b3MulSV(@as(f32, 1.0) / 3.0, c.b3Add(v1.position, c.b3Add(v2.position, v3.position)));
    face.plane = plane;
    face.flipped = c.b3PlaneSeparation(plane, b.interiorPoint) > 0.0;
    listInit(&face.conflictListHead.link);

    edge1.* = .{ .prev = edge3, .next = edge2, .origin = v1, .face = face, .twin = null, .finalIndex = edge1.finalIndex };
    edge2.* = .{ .prev = edge1, .next = edge3, .origin = v2, .face = face, .twin = null, .finalIndex = edge2.finalIndex };
    edge3.* = .{ .prev = edge2, .next = edge1, .origin = v3, .face = face, .twin = null, .finalIndex = edge3.finalIndex };

    return face;
}

/// Remove face and add to free list.
fn retireFace(b: *Builder, face: *QHFace) void {
    // Sometimes a cone face gets merged and never added to the list.
    if (listContains(&face.link)) {
        listRemove(&face.link);
    }

    face.edge = null;
    // link.prev is already null after remove (or was never set).
    face.link.next = if (b.faceFreeHead) |head| &head.link else null;
    b.faceFreeHead = face;
}

fn buildBounds(vertexCount: c_int, vertices: [*]const Vec3) c.b3AABB {
    var bounds = c.B3_BOUNDS3_EMPTY;
    for (0..@intCast(vertexCount)) |i| {
        bounds.lowerBound = c.b3Min(bounds.lowerBound, vertices[i]);
        bounds.upperBound = c.b3Max(bounds.upperBound, vertices[i]);
    }
    return bounds;
}

fn findFarthestPointsAlongCardinalAxes(index1Out: *c_int, index2Out: *c_int, tolerance: f32, vertexCount: c_int, vertexBase: [*]const Vec3) void {
    index1Out.* = null_index;
    index2Out.* = null_index;

    const v0 = vertexBase[0];
    var minPt = [3]Vec3{ v0, v0, v0 };
    var maxPt = [3]Vec3{ v0, v0, v0 };

    var minIndex = [3]c_int{ 0, 0, 0 };
    var maxIndex = [3]c_int{ 0, 0, 0 };

    var i: c_int = 1;
    while (i < vertexCount) : (i += 1) {
        const v = vertexBase[@intCast(i)];

        if (v.x < minPt[axis_x].x) {
            minPt[axis_x] = v;
            minIndex[axis_x] = i;
        } else if (v.x > maxPt[axis_x].x) {
            maxPt[axis_x] = v;
            maxIndex[axis_x] = i;
        }

        if (v.y < minPt[axis_y].y) {
            minPt[axis_y] = v;
            minIndex[axis_y] = i;
        } else if (v.y > maxPt[axis_y].y) {
            maxPt[axis_y] = v;
            maxIndex[axis_y] = i;
        }

        if (v.z < minPt[axis_z].z) {
            minPt[axis_z] = v;
            minIndex[axis_z] = i;
        } else if (v.z > maxPt[axis_z].z) {
            maxPt[axis_z] = v;
            maxIndex[axis_z] = i;
        }
    }

    const distance: Vec3 = .{
        .x = maxPt[axis_x].x - minPt[axis_x].x,
        .y = maxPt[axis_y].y - minPt[axis_y].y,
        .z = maxPt[axis_z].z - minPt[axis_z].z,
    };

    const distanceArray = [3]f32{ distance.x, distance.y, distance.z };
    const maxElement: usize = @intCast(c.b3MaxElementIndex(distance));

    if (distanceArray[maxElement] > 2.0 * tolerance) {
        index1Out.* = minIndex[maxElement];
        index2Out.* = maxIndex[maxElement];
    }
}

fn findFarthestPointFromLine(index1: c_int, index2: c_int, tolerance: f32, vertexCount: c_int, vertexBase: [*]const Vec3) c_int {
    const a = vertexBase[@intCast(index1)];
    const b = vertexBase[@intCast(index2)];

    // |ap x ab|^2 / |ab|^2 is the squared perpendicular distance from p to the line.
    // Compares against (2 * tolerance)^2
    const ab = c.b3Sub(b, a);
    const abLengthSqr = c.b3Dot(ab, ab);
    base.assert(abLengthSqr > 0.0);

    const invAbLengthSqr = 1.0 / abLengthSqr;
    var maxDistanceSqr = 4.0 * tolerance * tolerance;
    var maxIndex = null_index;

    var i: c_int = 0;
    while (i < vertexCount) : (i += 1) {
        if (i == index1 or i == index2) continue;

        const ap = c.b3Sub(vertexBase[@intCast(i)], a);
        const cross = c.b3Cross(ap, ab);
        const distanceSqr = c.b3Dot(cross, cross) * invAbLengthSqr;
        if (distanceSqr > maxDistanceSqr) {
            maxDistanceSqr = distanceSqr;
            maxIndex = i;
        }
    }

    return maxIndex;
}

fn findFarthestPointFromPlane(index1: c_int, index2: c_int, index3: c_int, tolerance: f32, vertexCount: c_int, vertexBase: [*]const Vec3) c_int {
    const a = vertexBase[@intCast(index1)];
    const b = vertexBase[@intCast(index2)];
    const p3 = vertexBase[@intCast(index3)];

    const plane = c.b3MakePlaneFromPoints(a, b, p3);

    var maxDistance = 2.0 * tolerance;
    var maxIndex = null_index;

    var i: c_int = 0;
    while (i < vertexCount) : (i += 1) {
        if (i == index1 or i == index2 or i == index3) continue;

        const distance = @abs(c.b3PlaneSeparation(plane, vertexBase[@intCast(i)]));
        if (distance > maxDistance) {
            maxDistance = distance;
            maxIndex = i;
        }
    }

    return maxIndex;
}

fn isEdgeConvex(edge: *const QHHalfEdge, tolerance: f32) bool {
    const distance = c.b3PlaneSeparation(edge.face.?.plane, edge.twin.?.face.?.centroid);
    return distance < -tolerance;
}

fn isEdgeConcave(edge: *const QHHalfEdge, tolerance: f32) bool {
    const distance = c.b3PlaneSeparation(edge.face.?.plane, edge.twin.?.face.?.centroid);
    return distance > tolerance;
}

fn vertexCountOfFace(face: *const QHFace) c_int {
    var count: c_int = 0;
    var edge = face.edge.?;
    while (true) {
        count += 1;
        edge = edge.next.?;
        if (edge == face.edge) break;
    }
    return count;
}

fn nthEdge(face: *QHFace, index: c_int) *QHHalfEdge {
    var edge = face.edge.?;
    var i = index;
    while (i > 0) : (i -= 1) {
        base.assert(edge.face == face);
        edge = edge.next.?;
    }
    return edge;
}

fn linkFace(face: *QHFace, index: c_int, twin: *QHHalfEdge) void {
    base.assert(face != twin.face);

    const edge = nthEdge(face, index);

    base.assert(edge != twin);
    edge.twin = twin;
    twin.twin = edge;
}

fn linkFaces(face1: *QHFace, index1: c_int, face2: *QHFace, index2: c_int) void {
    base.assert(face1 != face2);

    const edge1 = nthEdge(face1, index1);
    const edge2 = nthEdge(face2, index2);

    base.assert(edge1 != edge2);
    edge1.twin = edge2;
    edge2.twin = edge1;
}

fn newellPlane(face: *QHFace) bool {
    var count: c_int = 0;
    var centroid = c.b3Vec3_zero;
    var normal = c.b3Vec3_zero;

    var edge = face.edge.?;
    base.assert(edge.face == face);

    // Use the first vertex as the origin to reduce round-off
    const origin = edge.origin.?.position;

    while (true) {
        const twin = edge.twin.?;
        base.assert(twin.twin == edge);

        const v1 = c.b3Sub(edge.origin.?.position, origin);
        const v2 = c.b3Sub(twin.origin.?.position, origin);

        count += 1;
        centroid = c.b3Add(centroid, v1);
        normal.x += (v1.y - v2.y) * (v1.z + v2.z);
        normal.y += (v1.z - v2.z) * (v1.x + v2.x);
        normal.z += (v1.x - v2.x) * (v1.y + v2.y);

        edge = edge.next.?;
        if (edge == face.edge) break;
    }

    const length = c.b3Length(normal);
    if (count < 3 or (length > 0.0) == false) {
        return false;
    }

    centroid = c.b3MulSV(1.0 / @as(f32, @floatFromInt(count)), centroid);
    centroid = c.b3Add(centroid, origin);
    normal = c.b3MulSV(1.0 / length, normal);

    face.centroid = centroid;
    face.plane = c.b3MakePlaneFromNormalAndPoint(normal, centroid);
    face.area = 0.5 * length;
    return true;
}

fn checkConsistency(face: *const QHFace) bool {
    if (face.mark == mark_delete) return false;

    if (vertexCountOfFace(face) < 3) return false;

    var edge = face.edge.?;
    while (true) {
        const twin = edge.twin orelse return false;
        const twinFace = twin.face orelse return false;
        if (twinFace == face) return false;
        if (twinFace.mark == mark_delete) return false;
        if (twin.twin != edge) return false;
        if (edge.next.?.origin != twin.origin) return false;
        if (edge.origin != twin.next.?.origin) return false;
        if (edge.face != face) return false;

        edge = edge.next.?;
        if (edge == face.edge) break;
    }

    return true;
}

fn computeTolerance(b: *Builder, pointCount: c_int, points: [*]const Vec3) void {
    const bounds = buildBounds(pointCount, points);
    const maxAbs = c.b3Max(c.b3Abs(bounds.lowerBound), c.b3Abs(bounds.upperBound));

    const maxSum = maxAbs.x + maxAbs.y + maxAbs.z;
    const maxCoord = c.b3MaxFloat(maxAbs.x, c.b3MaxFloat(maxAbs.y, maxAbs.z));
    const maxDistance = c.b3MinFloat(c.B3_SQRT3 * maxCoord, maxSum);

    const tolerance = (3.0 * maxDistance * 1.01 + maxCoord) * flt_epsilon;

    b.tolerance = tolerance;
    b.minRadius = 4.0 * b.tolerance;
    b.minOutside = 2.0 * b.minRadius;
    base.assert(b.minRadius < b.minOutside + 3.0 * flt_epsilon);
}

fn buildInitialHull(b: *Builder, pointCount: c_int, points: [*]const Vec3) bool {
    var index1: c_int = undefined;
    var index2: c_int = undefined;
    findFarthestPointsAlongCardinalAxes(&index1, &index2, b.tolerance, pointCount, points);
    if (index1 < 0 or index2 < 0) return false;

    var index3 = findFarthestPointFromLine(index1, index2, b.tolerance, pointCount, points);
    if (index3 < 0) return false;

    const index4 = findFarthestPointFromPlane(index1, index2, index3, b.tolerance, pointCount, points);
    if (index4 < 0) return false;

    const v1 = c.b3Sub(points[@intCast(index1)], points[@intCast(index4)]);
    const v2 = c.b3Sub(points[@intCast(index2)], points[@intCast(index4)]);
    const v3 = c.b3Sub(points[@intCast(index3)], points[@intCast(index4)]);

    if (c.b3ScalarTripleProduct(v1, v2, v3) < 0.0) {
        std.mem.swap(c_int, &index2, &index3);
    }

    b.interiorPoint = c.b3Vec3_zero;
    b.interiorPoint = c.b3Add(b.interiorPoint, points[@intCast(index1)]);
    b.interiorPoint = c.b3Add(b.interiorPoint, points[@intCast(index2)]);
    b.interiorPoint = c.b3Add(b.interiorPoint, points[@intCast(index3)]);
    b.interiorPoint = c.b3Add(b.interiorPoint, points[@intCast(index4)]);
    b.interiorPoint = c.b3MulSV(0.25, b.interiorPoint);

    const vertex1 = newVertex(b, points[@intCast(index1)]);
    listPushBack(&b.vertexList.link, &vertex1.link);
    const vertex2 = newVertex(b, points[@intCast(index2)]);
    listPushBack(&b.vertexList.link, &vertex2.link);
    const vertex3 = newVertex(b, points[@intCast(index3)]);
    listPushBack(&b.vertexList.link, &vertex3.link);
    const vertex4 = newVertex(b, points[@intCast(index4)]);
    listPushBack(&b.vertexList.link, &vertex4.link);

    const face1 = newFace(b, vertex1, vertex2, vertex3);
    listPushBack(&b.faceList.link, &face1.link);
    const face2 = newFace(b, vertex4, vertex2, vertex1);
    listPushBack(&b.faceList.link, &face2.link);
    const face3 = newFace(b, vertex4, vertex3, vertex2);
    listPushBack(&b.faceList.link, &face3.link);
    const face4 = newFace(b, vertex4, vertex1, vertex3);
    listPushBack(&b.faceList.link, &face4.link);

    linkFaces(face1, 0, face2, 1);
    linkFaces(face1, 1, face3, 1);
    linkFaces(face1, 2, face4, 1);

    linkFaces(face2, 0, face3, 2);
    linkFaces(face3, 0, face4, 2);
    linkFaces(face4, 0, face2, 2);

    var index: c_int = 0;
    while (index < pointCount) : (index += 1) {
        if (index == index1 or index == index2 or index == index3 or index == index4) continue;

        const point = points[@intCast(index)];

        var maxDistance = b.minOutside;
        var maxFace: ?*QHFace = null;

        var node = b.faceList.link.next.?;
        while (node != &b.faceList.link) : (node = node.next.?) {
            const face = faceOf(node);
            const distance = c.b3PlaneSeparation(face.plane, point);
            if (distance > maxDistance) {
                maxDistance = distance;
                maxFace = face;
            }
        }

        if (maxFace) |face| {
            const vertex = newVertex(b, point);
            vertex.conflictFace = face;
            listPushBack(&face.conflictListHead.link, &vertex.link);
            if (maxDistance > face.maxConflictDistance) {
                face.maxConflictDistance = maxDistance;
                face.maxConflict = vertex;
            }
        }
    }

    return true;
}

/// Recompute the farthest-conflict cache after a face's plane changes.
/// Walks the existing conflict list once; cost is bounded by that list, not the global pool.
fn recacheConflicts(face: *QHFace, minOutside: f32) void {
    var maxVertex: ?*QHVertex = null;
    var maxDistance = minOutside;

    var node = face.conflictListHead.link.next.?;
    while (node != &face.conflictListHead.link) : (node = node.next.?) {
        const vertex = vertexOf(node);
        const distance = c.b3PlaneSeparation(face.plane, vertex.position);
        if (distance > maxDistance) {
            maxDistance = distance;
            maxVertex = vertex;
        }
    }

    face.maxConflict = maxVertex;
    face.maxConflictDistance = maxDistance;
}

fn nextConflictVertex(b: *Builder) ?*QHVertex {
    var maxVertex: ?*QHVertex = null;
    var maxDistance = b.minOutside;

    var faceNode = b.faceList.link.next.?;
    while (faceNode != &b.faceList.link) : (faceNode = faceNode.next.?) {
        const face = faceOf(faceNode);
        if (face.maxConflict != null and face.maxConflictDistance > maxDistance) {
            maxDistance = face.maxConflictDistance;
            maxVertex = face.maxConflict;
        }
    }

    return maxVertex;
}

/// Move every conflict vertex of `face` onto the orphaned list and clear their conflictFace.
fn drainConflictList(b: *Builder, face: *QHFace) void {
    var node = face.conflictListHead.link.next.?;
    while (node != &face.conflictListHead.link) {
        const orphan = vertexOf(node);
        node = node.next.?;

        orphan.conflictFace = null;
        listRemove(&orphan.link);
        listPushBack(&b.orphanedList.link, &orphan.link);
    }
    base.assert(listEmpty(&face.conflictListHead.link));
}

/// Mark a face for deletion, drain its conflict list, and populate a fresh DFS frame for it.
/// `entryEdge` is the half-edge in `face` whose twin lies in the just-deleted parent face, or
/// null for the seed. The frame skips `entryEdge` on recursive entries (it would be ignored
/// anyway since the parent's mark is now DELETE, but skipping saves one iteration).
fn enterHorizonFace(b: *Builder, face: *QHFace, entryEdge: ?*QHHalfEdge, frameOut: *HorizonFrame) void {
    face.mark = mark_delete;
    drainConflictList(b, face);

    frameOut.face = face;
    frameOut.started = false;
    if (entryEdge) |entry| {
        frameOut.startEdge = entry;
        frameOut.edge = entry.next.?;
    } else {
        frameOut.startEdge = face.edge.?;
        frameOut.edge = face.edge.?;
    }
}

fn buildHorizon(b: *Builder, apex: *QHVertex, seed: *QHFace) void {
    const stack = b.horizonStack;
    var top: usize = 0;

    base.assert(top < b.horizonStackCapacity);
    enterHorizonFace(b, seed, null, &stack[top]);
    top += 1;

    while (top > 0) {
        const f = &stack[top - 1];

        if (f.started and f.edge == f.startEdge) {
            top -= 1;
            continue;
        }
        f.started = true;

        const edge = f.edge;
        const twin = edge.twin.?;
        f.edge = edge.next.?;

        if (twin.face.?.mark != mark_visible) continue;

        const distance = c.b3PlaneSeparation(twin.face.?.plane, apex.position);
        if (distance > b.minRadius) {
            base.assert(top < b.horizonStackCapacity);
            enterHorizonFace(b, twin.face.?, twin, &stack[top]);
            top += 1;
        } else {
            base.assert(b.horizonCount < b.horizonCapacity);
            b.horizon[@intCast(b.horizonCount)] = edge;
            b.horizonCount += 1;
        }
    }
}

fn buildCone(b: *Builder, apex: *QHVertex) void {
    for (b.horizon[0..@intCast(b.horizonCount)]) |edge| {
        base.assert(edge.twin.?.twin == edge);

        const face = newFace(b, apex, edge.origin.?, edge.twin.?.origin.?);
        base.assert(b.coneCount < b.coneCapacity);
        b.cone[@intCast(b.coneCount)] = face;
        b.coneCount += 1;

        linkFace(face, 1, edge.twin.?);
    }

    var face1 = b.cone[@intCast(b.coneCount - 1)];
    for (b.cone[0..@intCast(b.coneCount)]) |face2| {
        linkFaces(face1, 2, face2, 0);
        face1 = face2;
    }
}

/// Retire half-edges in the half-open ring range [begin, end) by pushing each onto edgeFreeHead.
/// The caller has already detached these edges from the live face ring (rewire happens before
/// destroy), so they are unreachable from the live hull.
fn destroyEdges(b: *Builder, begin: *QHHalfEdge, end: *QHHalfEdge) void {
    var edge = begin;
    while (edge != end) {
        const next = edge.next.?;
        retireEdge(b, edge);
        edge = next;
    }
}

fn connectEdges(b: *Builder, prev: *QHHalfEdge, next: *QHHalfEdge) void {
    base.assert(prev != next);
    base.assert(prev.face == next.face);

    // If both shared neighbors are the same face, prev and next together would orphan that face.
    if (prev.twin.?.face == next.twin.?.face) {
        // next is redundant.
        if (next.face.?.edge == next) {
            next.face.?.edge = prev;
        }

        var twin: *QHHalfEdge = undefined;
        if (vertexCountOfFace(prev.twin.?.face.?) == 3) {
            // Capture all 3 half-edges of the dead triangle before the rewire overwrites prev.twin.
            const deadEdge0 = prev.twin.?; // prev.twin (will be rewired below)
            const deadEdge1 = next.twin.?; // next.twin
            const deadEdge2 = next.twin.?.prev.?; // third edge of the dead triangle

            twin = deadEdge2.twin.?;
            base.assert(twin.face.?.mark != mark_delete);

            if (twin.face == prev.face) {
                b.failed = true;
                return;
            }

            const opposingFace = prev.twin.?.face.?;
            opposingFace.mark = mark_delete;
            base.assert(b.mergedFacesCount < b.mergedFacesCapacity);
            b.mergedFaces[@intCast(b.mergedFacesCount)] = opposingFace;
            b.mergedFacesCount += 1;

            prev.next = next.next;
            prev.next.?.prev = prev;

            prev.twin = twin;
            twin.twin = prev;

            // Drop the redundant vertex (slot abandoned in the bump allocator).
            listRemove(&next.origin.?.link);

            // Retire the 3 half-edges of the dead triangle now that the rewire is complete.
            retireEdge(b, deadEdge0);
            retireEdge(b, deadEdge1);
            retireEdge(b, deadEdge2);
        } else {
            twin = next.twin.?;

            if (twin.face.?.edge == prev.twin) {
                twin.face.?.edge = twin;
            }

            twin.next = prev.twin.?.next;
            twin.next.?.prev = twin;
            // prev.twin slot is retired to the edge free list.
            retireEdge(b, prev.twin.?);

            prev.next = next.next;
            prev.next.?.prev = prev;

            prev.twin = twin;
            twin.twin = prev;

            // Drop the redundant vertex (slot abandoned in the bump allocator).
            listRemove(&next.origin.?.link);
        }

        // Twin.face changed shape; recompute its plane and refresh its cached max conflict.
        if (newellPlane(twin.face.?) == false) {
            b.failed = true;
            return;
        }

        recacheConflicts(twin.face.?, b.minOutside);
    } else {
        prev.next = next;
        next.prev = prev;
    }
}

fn absorbFaces(b: *Builder, face: *QHFace) void {
    for (b.mergedFaces[0..@intCast(b.mergedFacesCount)]) |merged| {
        base.assert(merged.mark == mark_delete);
        const head = &merged.conflictListHead.link;

        var node = head.next.?;
        while (node != head) {
            const vertex = vertexOf(node);
            node = node.next.?;

            listRemove(&vertex.link);

            const distance = c.b3PlaneSeparation(face.plane, vertex.position);
            if (distance > b.minOutside) {
                listPushBack(&face.conflictListHead.link, &vertex.link);
                vertex.conflictFace = face;
                if (distance > face.maxConflictDistance) {
                    face.maxConflictDistance = distance;
                    face.maxConflict = vertex;
                }
            } else {
                listPushBack(&b.orphanedList.link, &vertex.link);
                vertex.conflictFace = null;
            }
        }

        base.assert(listEmpty(head));

        // Conflict list is now drained. Retire this face to the free list.
        retireFace(b, merged);
    }
}

fn connectFaces(b: *Builder, edge: *QHHalfEdge) void {
    const face = edge.face.?;

    const twin = edge.twin.?;

    var edgePrev = edge.prev.?;
    var edgeNext = edge.next.?;
    var twinPrev = twin.prev.?;
    var twinNext = twin.next.?;

    while (edgePrev.twin.?.face == twin.face) {
        base.assert(edgePrev.twin == twinNext);
        base.assert(twinNext.twin == edgePrev);

        edgePrev = edgePrev.prev.?;
        twinNext = twinNext.next.?;

        if (edgePrev == edge) {
            b.failed = true;
            return;
        }
    }
    base.assert(edgePrev.face != twinNext.face);

    while (edgeNext.twin.?.face == twin.face) {
        base.assert(edgeNext.twin == twinPrev);
        base.assert(twinPrev.twin == edgeNext);

        edgeNext = edgeNext.next.?;
        twinPrev = twinPrev.prev.?;

        if (edgeNext == edge) {
            b.failed = true;
            return;
        }
    }
    base.assert(edgeNext.face != twinPrev.face);

    face.edge = edgePrev;

    // Discard opposing face. mergedFaces is single-buffered: connectFaces does not nest.
    b.mergedFacesCount = 0;
    base.assert(b.mergedFacesCount < b.mergedFacesCapacity);
    b.mergedFaces[@intCast(b.mergedFacesCount)] = twin.face.?;
    b.mergedFacesCount += 1;
    twin.face.?.mark = mark_delete;
    twin.face.?.edge = null;

    var absorbed = twinNext;
    while (absorbed != twinPrev.next) : (absorbed = absorbed.next.?) {
        absorbed.face = face;
    }

    destroyEdges(b, edgePrev.next.?, edgeNext);
    destroyEdges(b, twinPrev.next.?, twinNext);

    if (twinNext == twinPrev and edgePrev.twin.?.face == twinNext.twin.?.face) {
        b.failed = true;
        return;
    }

    connectEdges(b, edgePrev, twinNext);
    if (b.failed) return;

    connectEdges(b, twinPrev, edgeNext);
    if (b.failed or newellPlane(face) == false) {
        b.failed = true;
        return;
    }

    // Existing conflicts now have stale distances under the new plane; absorbFaces will then
    // add more incrementally and update the cache as it goes.
    recacheConflicts(face, b.minOutside);

    absorbFaces(b, face);
}

fn mergeConcave(b: *Builder, face: *QHFace) bool {
    var edge = face.edge.?;
    while (true) {
        const twin = edge.twin.?;

        if (isEdgeConcave(edge, b.minRadius) or isEdgeConcave(twin, b.minRadius)) {
            connectFaces(b, edge);
            return b.failed == false;
        }

        edge = edge.next.?;
        if (edge == face.edge) break;
    }

    return false;
}

fn mergeCoplanar(b: *Builder, face: *QHFace) bool {
    var edge = face.edge.?;
    while (true) {
        const twin = edge.twin.?;

        if (!isEdgeConvex(edge, b.minRadius) or !isEdgeConvex(twin, b.minRadius)) {
            connectFaces(b, edge);
            return b.failed == false;
        }

        edge = edge.next.?;
        if (edge == face.edge) break;
    }

    return false;
}

fn mergeFaces(b: *Builder) void {
    const cone = b.cone[0..@intCast(b.coneCount)];
    for (cone) |face| {
        if (face.mark == mark_visible and face.flipped) {
            face.flipped = false;

            var bestArea: f32 = 0;
            var bestEdge: ?*QHHalfEdge = null;

            var edge = face.edge.?;
            while (true) {
                const twin = edge.twin.?;
                const area = twin.face.?.area;
                if (area > bestArea) {
                    bestArea = area;
                    bestEdge = edge;
                }

                edge = edge.next.?;
                if (edge == face.edge) break;
            }

            base.assert(bestEdge != null);
            connectFaces(b, bestEdge.?);
            if (b.failed) return;
        }
    }

    for (cone) |face| {
        if (face.mark == mark_visible) {
            while (mergeConcave(b, face)) {}

            if (b.failed) return;
        }
    }

    for (cone) |face| {
        if (face.mark == mark_visible) {
            while (mergeCoplanar(b, face)) {}

            if (b.failed) return;
        }
    }
}

fn resolveVertices(b: *Builder) void {
    var node = b.orphanedList.link.next.?;
    while (node != &b.orphanedList.link) {
        const vertex = vertexOf(node);
        node = node.next.?;
        listRemove(&vertex.link);

        var maxDistance = b.minOutside;
        var maxFace: ?*QHFace = null;

        for (b.cone[0..@intCast(b.coneCount)]) |face| {
            if (face.mark == mark_visible) {
                const distance = c.b3PlaneSeparation(face.plane, vertex.position);
                if (distance > maxDistance) {
                    maxDistance = distance;
                    maxFace = face;
                }
            }
        }

        if (maxFace) |face| {
            base.assert(face.mark == mark_visible);
            listPushBack(&face.conflictListHead.link, &vertex.link);
            vertex.conflictFace = face;
            if (maxDistance > face.maxConflictDistance) {
                face.maxConflictDistance = maxDistance;
                face.maxConflict = vertex;
            }
        }
        // Otherwise: vertex is interior to the hull. Its slot in the bump pool is abandoned.
    }

    base.assert(listEmpty(&b.orphanedList.link));
}

fn resolveFaces(b: *Builder) void {
    // Splice deleted faces out of the face list. Faces already retired by absorbFaces are no
    // longer on faceList, so guard with listContains before removing.
    var node = b.faceList.link.next.?;
    while (node != &b.faceList.link) {
        const face = faceOf(node);
        node = node.next.?;

        if (face.mark == mark_delete and listContains(&face.link)) {
            base.assert(listEmpty(&face.conflictListHead.link));

            // Each half-edge is owned by exactly one face, so ring walks over the
            // dead region retire every interior edge exactly once. Merge deleted
            // faces are already off the face list.
            const start = face.edge.?;
            var edge = start;
            while (true) {
                const next = edge.next.?;
                retireEdge(b, edge);
                edge = next;
                if (edge == start) break;
            }

            retireFace(b, face);
        }
    }

    for (b.cone[0..@intCast(b.coneCount)]) |face| {
        if (face.mark == mark_delete) continue;
        listPushBack(&b.faceList.link, &face.link);
    }
}

fn addVertexToHull(b: *Builder, vertex: *QHVertex) void {
    const face = vertex.conflictFace.?;
    vertex.conflictFace = null;
    listRemove(&vertex.link);
    listPushBack(&b.vertexList.link, &vertex.link);

    b.horizonCount = 0;
    buildHorizon(b, vertex, face);
    base.assert(b.horizonCount >= 3);

    b.coneCount = 0;
    buildCone(b, vertex);
    base.assert(b.coneCount >= 3);

    mergeFaces(b);
    if (b.failed) return;

    resolveVertices(b);
    resolveFaces(b);
}

fn cleanHull(b: *Builder, origin: Vec3) void {
    var faceCount: c_int = 0;
    var halfEdgeCount: c_int = 0;

    var faceNode = b.faceList.link.next.?;
    while (faceNode != &b.faceList.link) : (faceNode = faceNode.next.?) {
        const face = faceOf(faceNode);
        var edge = face.edge.?;

        while (true) {
            edge.origin.?.reachable = true;
            edge = edge.next.?;
            halfEdgeCount += 1;
            if (edge == face.edge) break;
        }

        face.plane.offset += c.b3Dot(face.plane.normal, origin);
        face.centroid = c.b3Add(face.centroid, origin);
        faceCount += 1;
    }

    var vertexCount: c_int = 0;
    var node = b.vertexList.link.next.?;
    while (node != &b.vertexList.link) {
        const vertex = vertexOf(node);
        node = node.next.?;

        if (!vertex.reachable) {
            listRemove(&vertex.link);
        } else {
            vertex.position = c.b3Add(vertex.position, origin);
            vertexCount += 1;
        }
    }

    b.interiorPoint = c.b3Add(b.interiorPoint, origin);

    b.finalVertexCount = vertexCount;
    b.finalHalfEdgeCount = halfEdgeCount;
    b.finalFaceCount = faceCount;
}

fn isConsistent(b: *Builder) bool {
    const v = b.finalVertexCount;
    const e = @divTrunc(b.finalHalfEdgeCount, 2);
    const f = b.finalFaceCount;

    if (v - e + f != 2 or f < 4) return false;

    var faceNode = b.faceList.link.next.?;
    while (faceNode != &b.faceList.link) : (faceNode = faceNode.next.?) {
        const face = faceOf(faceNode);
        if (face.edge.?.face != face) return false;

        if (!checkConsistency(face)) return false;

        if (c.b3PlaneSeparation(face.plane, b.interiorPoint) > 0) return false;

        if (face.mark != mark_visible) return false;

        var edge = face.edge.?;
        while (true) {
            if (edge.next.?.origin != edge.twin.?.origin) return false;
            if (edge.prev.?.next != edge) return false;
            if (edge.next.?.prev != edge) return false;
            if (edge.twin.?.twin != edge) return false;
            if (edge.face != face) return false;
            if (c.b3DistanceSquared(edge.origin.?.position, edge.twin.?.origin.?.position) < 1000.0 * flt_min) return false;

            edge = edge.next.?;
            if (edge == face.edge) break;
        }
    }

    return true;
}

/// Determine if this hull is too thin to be usable as a collision shape.
fn isThin(b: *Builder) bool {
    const first = vertexOf(b.vertexList.link.next.?);
    var lower = first.position;
    var upper = first.position;
    var node = b.vertexList.link.next.?;
    while (node != &b.vertexList.link) : (node = node.next.?) {
        const vertex = vertexOf(node);
        lower = c.b3Min(lower, vertex.position);
        upper = c.b3Max(upper, vertex.position);
    }

    const extent = c.b3Sub(upper, lower);
    const maxExtent = c.b3MaxFloat(extent.x, c.b3MaxFloat(extent.y, extent.z));
    const minWidth = c.b3MaxFloat(0.001 * maxExtent, linearSlop());

    var faceNode = b.faceList.link.next.?;
    while (faceNode != &b.faceList.link) : (faceNode = faceNode.next.?) {
        const face = faceOf(faceNode);
        var width: f32 = 0.0;
        node = b.vertexList.link.next.?;
        while (node != &b.vertexList.link) : (node = node.next.?) {
            const vertex = vertexOf(node);
            width = c.b3MaxFloat(width, -c.b3PlaneSeparation(face.plane, vertex.position));
            if (width >= minWidth) break;
        }

        if (width < minWidth) return true;
    }

    return false;
}

/// Returns false if hull creation failed.
fn construct(b: *Builder, points: [*]const Vec3, pointCount: c_int, maxVertexCount: c_int, origin: Vec3, shiftedPoints: [*]Vec3) bool {
    if (pointCount < 4) return false;

    for (0..@intCast(pointCount)) |i| {
        shiftedPoints[i] = c.b3Sub(points[i], origin);
    }

    computeTolerance(b, pointCount, shiftedPoints);
    const haveInitialHull = buildInitialHull(b, pointCount, shiftedPoints);
    if (haveInitialHull == false) return false;

    var budget = c.b3ClampInt(maxVertexCount - 4, 0, hull_max_count - 4);

    var vertex = nextConflictVertex(b);
    while (vertex != null and budget > 0) {
        addVertexToHull(b, vertex.?);
        if (b.failed) return false;

        vertex = nextConflictVertex(b);
        budget -= 1;
    }

    if (isThin(b)) return false;

    cleanHull(b, origin);
    return isConsistent(b);
}

const HullWorkSizes = struct {
    vertexCapacity: c_int,
    edgeCapacity: c_int,
    faceCapacity: c_int,
    horizonCapacity: c_int,
    coneCapacity: c_int,
    mergedFacesCapacity: c_int,
    horizonStackCapacity: c_int,
    totalBytes: usize,

    offsetVertex: usize,
    offsetEdge: usize,
    offsetFace: usize,
    offsetHorizon: usize,
    offsetCone: usize,
    offsetMergedFaces: usize,
    offsetHorizonStack: usize,
    offsetShiftedPoints: usize,
};

/// Bytes of `count` items of T.
fn arrayBytes(count: c_int, comptime T: type) usize {
    return @as(usize, @intCast(count)) * @sizeOf(T);
}

fn computeHullWorkSizes(pointCount: c_int, clampedMaxCount: c_int) HullWorkSizes {
    var s: HullWorkSizes = undefined;
    // Output point limit
    const M = clampedMaxCount;

    // Vertices: 4 initial hull vertices + at most one per remaining input point. No free list.
    s.vertexCapacity = pointCount + 4;

    // Edges and faces use free-list recycling; capacity is proportional to live hull size.
    // edgeCapacity: peak is ~twice live edges plus cone edges. Minimum 48.
    s.edgeCapacity = c.b3MaxInt(48, 24 * M - 48);

    // faceCapacity: peak intermediate state live faces (<=2*M-4) plus full cone (<=3*M-6). Minimum 16.
    s.faceCapacity = c.b3MaxInt(16, 5 * M - 10);

    // Horizon/cone bounded by current half-edge count. Merged faces by face count.
    s.horizonCapacity = c.b3MaxInt(6, 3 * M - 6);
    s.coneCapacity = s.horizonCapacity;
    s.mergedFacesCapacity = c.b3MaxInt(4, 2 * M - 4);

    // Horizon DFS depth is bounded by the number of live faces (Euler: <=2*M-4).
    s.horizonStackCapacity = c.b3MaxInt(4, 2 * M - 4);

    var offset: usize = 0;

    s.offsetVertex = offset;
    offset = c.b3AlignUp8(offset + arrayBytes(s.vertexCapacity, QHVertex));

    s.offsetEdge = offset;
    offset = c.b3AlignUp8(offset + arrayBytes(s.edgeCapacity, QHHalfEdge));

    s.offsetFace = offset;
    offset = c.b3AlignUp8(offset + arrayBytes(s.faceCapacity, QHFace));

    s.offsetHorizon = offset;
    offset = c.b3AlignUp8(offset + arrayBytes(s.horizonCapacity, *QHHalfEdge));

    s.offsetCone = offset;
    offset = c.b3AlignUp8(offset + arrayBytes(s.coneCapacity, *QHFace));

    s.offsetMergedFaces = offset;
    offset = c.b3AlignUp8(offset + arrayBytes(s.mergedFacesCapacity, *QHFace));

    s.offsetHorizonStack = offset;
    offset = c.b3AlignUp8(offset + arrayBytes(s.horizonStackCapacity, HorizonFrame));

    s.offsetShiftedPoints = offset;
    offset += arrayBytes(pointCount, Vec3);

    s.totalBytes = offset;
    return s;
}

fn initBuilder(b: *Builder, mem: [*]u8, s: *const HullWorkSizes) void {
    b.* = .{
        .vertexBase = @ptrCast(@alignCast(mem + s.offsetVertex)),
        .vertexCapacity = s.vertexCapacity,
        .edgeBase = @ptrCast(@alignCast(mem + s.offsetEdge)),
        .edgeCapacity = s.edgeCapacity,
        .faceBase = @ptrCast(@alignCast(mem + s.offsetFace)),
        .faceCapacity = s.faceCapacity,
        .horizon = @ptrCast(@alignCast(mem + s.offsetHorizon)),
        .horizonCapacity = s.horizonCapacity,
        .cone = @ptrCast(@alignCast(mem + s.offsetCone)),
        .coneCapacity = s.coneCapacity,
        .mergedFaces = @ptrCast(@alignCast(mem + s.offsetMergedFaces)),
        .mergedFacesCapacity = s.mergedFacesCapacity,
        .horizonStack = @ptrCast(@alignCast(mem + s.offsetHorizonStack)),
        .horizonStackCapacity = s.horizonStackCapacity,
    };
    listInit(&b.orphanedList.link);
    listInit(&b.vertexList.link);
    listInit(&b.faceList.link);
}

/// The b3GetHull*Write getters: an array hanging off the hull at a byte offset.
/// C returns NULL for offset 0; every hull built here has non-zero offsets.
fn hullArray(comptime T: type, hull: *HullData, offset: i32) [*]T {
    return @ptrFromInt(@intFromPtr(hull) + @as(usize, @intCast(offset)));
}

fn hullBytes(hull: *const HullData) []const u8 {
    return @as([*]const u8, @ptrCast(hull))[0..@intCast(hull.byteCount)];
}

/// b3Alloc + memcpy of the whole hull.
fn copyHull(hull: *const HullData) *HullData {
    const bytes = hullBytes(hull);
    const copy: [*]u8 = @ptrCast(c.b3Alloc(bytes.len).?);
    @memcpy(copy[0..bytes.len], bytes);
    return @ptrCast(@alignCast(copy));
}

fn updateHullEdgeCosines(hull: *HullData) void {
    const edges = c.b3GetHullEdges(hull);
    const planes = c.b3GetHullPlanes(hull);
    const cosines = hullArray(f32, hull, hull.edgeCosineOffset);
    const count: usize = @intCast(@divTrunc(hull.edgeCount, 2));

    for (0..count) |i| {
        cosines[i] = c.b3Dot(planes[edges[2 * i].face].normal, planes[edges[2 * i + 1].face].normal);
    }
}

pub export fn b3FindHullSupportVertex(hull: *const HullData, direction: Vec3) c_int {
    const W4 = @Vector(4, f32);
    var bestIndex = null_index;
    var bestDot = -flt_max;

    const vertexCount = hull.vertexCount;
    const vx = c.b3GetHullSoaVertices(hull);

    const soaVertexCount: usize = @intCast(c.b3GetHullSoaStride(vertexCount));
    const vy = vx + soaVertexCount;
    const vz = vy + soaVertexCount;

    const dx: W4 = @splat(direction.x);
    const dy: W4 = @splat(direction.y);
    const dz: W4 = @splat(direction.z);
    const four: W4 = @splat(4.0);
    var index: W4 = .{ 0.0, 1.0, 2.0, 3.0 };
    var bestDotW: W4 = @splat(-flt_max);
    var bestIndexW: W4 = @splat(-1.0);

    // Keep this at 4 wide to avoid regressing 4 wide platforms.
    const loopCount: usize = @intCast((vertexCount + 3) & ~@as(c_int, 3));
    var i: usize = 0;
    while (i < loopCount) : (i += 4) {
        const x: W4 = vx[i..][0..4].*;
        const y: W4 = vy[i..][0..4].*;
        const z: W4 = vz[i..][0..4].*;
        const dot = dx * x + dy * y + dz * z;
        const mask = dot > bestDotW;
        bestDotW = @select(f32, mask, dot, bestDotW);
        bestIndexW = @select(f32, mask, index, bestIndexW);
        index += four;
    }

    const dots: [4]f32 = bestDotW;
    const indices: [4]f32 = bestIndexW;

    for (dots, indices) |laneDot, laneIndexF| {
        const laneIndex: c_int = @intFromFloat(laneIndexF);
        if (laneIndex >= 0 and (laneDot > bestDot or (laneDot == bestDot and laneIndex < bestIndex))) {
            bestIndex = laneIndex;
            bestDot = laneDot;
        }
    }

    base.assert(0 <= bestIndex and bestIndex < vertexCount);
    return bestIndex;
}

pub export fn b3FindHullSupportFace(hull: *const HullData, direction: Vec3) c_int {
    var bestIndex = null_index;
    var bestDot = -flt_max;

    const faceCount = hull.faceCount;
    const planes = c.b3GetHullPlanes(hull);

    var index: c_int = 0;
    while (index < faceCount) : (index += 1) {
        const dot = c.b3Dot(planes[@intCast(index)].normal, direction);
        if (dot > bestDot) {
            bestDot = dot;
            bestIndex = index;
        }
    }
    base.assert(bestIndex >= 0);

    return bestIndex;
}

/// B3_ENABLE_VALIDATION is 0 under NDEBUG, so the C build has only this stub.
pub export fn b3IsValidHull(hull: *const HullData) bool {
    _ = hull;
    return true;
}

/// Shared by b3CreateCylinder and b3CreateCone: `count` pairs of a lower and an upper ring point.
fn createRings(count: c_int, lowerRadius: f32, lowerY: f32, upperRadius: f32, upperY: f32) ?*HullData {
    const pointCount = 2 * count;
    const bytes = arrayBytes(pointCount, Vec3);
    const mem = c.b3Alloc(bytes);
    base.assert(mem != null);
    const points: [*]Vec3 = @ptrCast(@alignCast(mem.?));

    var alpha: f32 = 0.0;
    const deltaAlpha = 2.0 * c.B3_PI / @as(f32, @floatFromInt(count));

    for (0..@intCast(count)) |index| {
        const sinAlpha = c.b3Sin(alpha);
        const cosAlpha = c.b3Cos(alpha);

        points[2 * index + 0] = .{ .x = lowerRadius * cosAlpha, .y = lowerY, .z = lowerRadius * sinAlpha };
        points[2 * index + 1] = .{ .x = upperRadius * cosAlpha, .y = upperY, .z = upperRadius * sinAlpha };

        alpha += deltaAlpha;
    }

    const hull = b3CreateHull(points, pointCount, pointCount);
    if (build_options.assert) {
        base.assert(hull.?.vertexCount == pointCount);
        base.assert(hull.?.edgeCount == 6 * count);
        base.assert(hull.?.faceCount == count + 2);
    }

    c.b3Free(points, bytes);

    return hull;
}

pub export fn b3CreateCylinder(height: f32, radius: f32, yOffset: f32, sides: c_int) ?*HullData {
    base.assert(height > 0.0);
    base.assert(radius > 0.0);
    base.assert(3 <= sides and sides <= 32);

    return createRings(sides, radius, yOffset, radius, yOffset + height);
}

pub export fn b3CreateCone(height: f32, radius1: f32, radius2: f32, slices: c_int) ?*HullData {
    base.assert(height > 0.0);
    base.assert(radius1 > 0.0);
    base.assert(radius2 > 0.0);
    base.assert(4 <= slices and slices <= 32);

    return createRings(slices, radius1, 0.0, radius2, height);
}

pub export fn b3CreateRock(radius: f32) ?*HullData {
    const pointCount = 10;

    // Golden ratio
    const phi = (1.0 + @sqrt(@as(f32, 5.0))) / 2.0;

    // Fibonacci lattice
    var points: [pointCount]Vec3 = undefined;

    // Azimuthal angle
    const theta = 2.0 * c.B3_PI / phi;

    var cs: c.b3CosSin = .{ .cosine = 1.0, .sine = 0.0 };
    const deltaCS = c.b3ComputeCosSin(theta);

    for (&points, 0..) |*point, i| {
        // Z coordinate
        const z = 1.0 - (2.0 * @as(f32, @floatFromInt(i)) + 1.0) / pointCount;
        // Radius in xy-plane
        const radius_XY = @sqrt(1.0 - z * z);

        point.x = radius * radius_XY * cs.cosine;
        point.y = radius * radius_XY * cs.sine;
        point.z = radius * z;

        const cs0 = cs;
        cs.cosine = deltaCS.cosine * cs0.cosine - deltaCS.sine * cs0.sine;
        cs.sine = deltaCS.sine * cs0.cosine + deltaCS.cosine * cs0.sine;
    }

    return b3CreateHull(&points, pointCount, pointCount);
}

/// PEEL's BasicRandom. This is just for testing.
fn nextComplexHullRandom(state: *u32) u32 {
    state.* = state.* *% 2147001325 +% 715136305;
    return state.*;
}

fn complexHullRandomFloat(state: *u32) f32 {
    return @as(f32, @floatFromInt(nextComplexHullRandom(state) & 0xffff)) / 65535.0 - 0.5;
}

fn complexHullRandomDirection(state: *u32) Vec3 {
    var point: Vec3 = undefined;
    while (true) {
        point.x = complexHullRandomFloat(state);
        point.y = complexHullRandomFloat(state);
        point.z = complexHullRandomFloat(state);
        const lengthSquared = c.b3Dot(point, point);
        if (!(lengthSquared > 0.25)) break;
    }

    return c.b3Normalize(point);
}

pub export fn b3CreateComplexHull(radius: f32) ?*HullData {
    const pointCount = 32;

    var points: [pointCount]Vec3 = undefined;
    var state: u32 = 42;
    for (&points) |*point| {
        point.* = c.b3MulSV(radius, complexHullRandomDirection(&state));
    }

    return b3CreateHull(&points, pointCount, pointCount);
}

fn updateHullBounds(hull: *HullData) void {
    const points = c.b3GetHullPoints(hull);
    const vertexCount: usize = @intCast(hull.vertexCount);

    base.assert(vertexCount > 0);
    var bounds: c.b3AABB = .{ .lowerBound = points[0], .upperBound = points[0] };

    for (1..vertexCount) |i| {
        const p = points[i];
        bounds.lowerBound = c.b3Min(bounds.lowerBound, p);
        bounds.upperBound = c.b3Max(bounds.upperBound, p);
    }

    hull.aabb = bounds;
}

/// M. Kallay - "Computing the Moment of Inertia of a Solid Defined by a Triangle Mesh"
fn updateHullBulkProperties(hull: *HullData) bool {
    const points = c.b3GetHullPoints(hull);
    const faces = c.b3GetHullFaces(hull);
    const edges = c.b3GetHullEdges(hull);
    const planes = c.b3GetHullPlanes(hull);

    var area: f32 = 0.0;
    var volume: f32 = 0.0;
    var center = c.b3Vec3_zero;

    // Use the first vertex to reduce round-off errors.
    const origin = points[0];

    var xx: f32 = 0.0;
    var xy: f32 = 0.0;
    var yy: f32 = 0.0;
    var xz: f32 = 0.0;
    var zz: f32 = 0.0;
    var yz: f32 = 0.0;

    const faceCount: usize = @intCast(hull.faceCount);

    for (0..faceCount) |faceIndex| {
        const edge1 = &edges[faces[faceIndex].edge];
        var edge2 = &edges[edge1.next];
        var edge3 = &edges[edge2.next];

        base.assert(edge1 != edge3);
        base.assert(edge1.origin < hull.vertexCount);

        const v1 = c.b3Sub(points[edge1.origin], origin);

        while (true) {
            base.assert(edge2.origin < hull.vertexCount);
            base.assert(edge3.origin < hull.vertexCount);

            const v2 = c.b3Sub(points[edge2.origin], origin);
            const v3 = c.b3Sub(points[edge3.origin], origin);

            area += c.b3Length(c.b3Cross(c.b3Sub(v2, v1), c.b3Sub(v3, v1)));

            const det = c.b3ScalarTripleProduct(v1, v2, v3);

            volume += det;

            const v4 = c.b3Add(v1, c.b3Add(v2, v3));
            center = c.b3Add(center, c.b3MulSV(det, v4));

            xx += det * (v1.x * v1.x + v2.x * v2.x + v3.x * v3.x + v4.x * v4.x);
            yy += det * (v1.y * v1.y + v2.y * v2.y + v3.y * v3.y + v4.y * v4.y);
            zz += det * (v1.z * v1.z + v2.z * v2.z + v3.z * v3.z + v4.z * v4.z);
            xy += det * (v1.x * v1.y + v2.x * v2.y + v3.x * v3.y + v4.x * v4.y);
            xz += det * (v1.x * v1.z + v2.x * v2.z + v3.x * v3.z + v4.x * v4.z);
            yz += det * (v1.y * v1.z + v2.y * v2.z + v3.y * v3.z + v4.y * v4.z);

            edge2 = edge3;
            edge3 = &edges[edge3.next];
            if (edge1 == edge3) break;
        }
    }

    const localCenter = if (volume > 0.0) c.b3MulSV(0.25 / volume, center) else c.b3Vec3_zero;
    center = c.b3Add(localCenter, origin);

    var radius = flt_max;
    for (planes[0..faceCount]) |plane| {
        const distance = c.b3PlaneSeparation(plane, center);
        radius = c.b3MinFloat(radius, -distance);
    }

    const inertia: c.b3Matrix3 = .{
        .cx = .{ .x = yy + zz, .y = -xy, .z = -xz },
        .cy = .{ .x = -xy, .y = xx + zz, .z = -yz },
        .cz = .{ .x = -xz, .y = -yz, .z = xx + yy },
    };

    const mass = volume / 6.0;

    var centralInertia = c.b3MulSM(@as(f32, 1.0) / 120.0, inertia);
    centralInertia = c.b3SubMM(centralInertia, c.b3Steiner(mass, localCenter));

    hull.center = center;
    hull.centralInertia = centralInertia;
    hull.volume = mass;
    hull.surfaceArea = 0.5 * area;
    hull.innerRadius = radius;

    if (mass <= 0.0) return false;
    if (volume <= 0.0) return false;
    if (area <= 0.0) return false;
    if (radius <= 0.0) return false;

    return true;
}

pub export fn b3CreateHull(points: [*]const Vec3, pointCount: c_int, maxVertexCount: c_int) ?*HullData {
    if (pointCount < 4) return null;

    const origin = points[0];
    const clampedMaxCount = c.b3ClampInt(maxVertexCount, 4, c.B3_MAX_HULL_VERTICES);

    // Single allocation for all working memory.
    const sizes = computeHullWorkSizes(pointCount, clampedMaxCount);
    const work: [*]u8 = @ptrCast(c.b3Alloc(sizes.totalBytes).?);

    var builder: Builder = undefined;
    initBuilder(&builder, work, &sizes);

    const shiftedPoints: [*]Vec3 = @ptrCast(@alignCast(work + sizes.offsetShiftedPoints));

    const ok = construct(&builder, points, pointCount, clampedMaxCount, origin, shiftedPoints);
    if (ok == false) {
        c.b3Free(work, sizes.totalBytes);
        return null;
    }

    if (builder.finalVertexCount > c.B3_MAX_HULL_VERTICES) {
        c.b3Log("hull final vertex count of %d exceeds limit of %d", builder.finalVertexCount, c.B3_MAX_HULL_VERTICES);
        c.b3Free(work, sizes.totalBytes);
        return null;
    }

    if (builder.finalFaceCount > c.B3_MAX_HULL_FACES) {
        c.b3Log("hull final face count of %d exceeds limit of %d", builder.finalFaceCount, c.B3_MAX_HULL_FACES);
        c.b3Free(work, sizes.totalBytes);
        return null;
    }

    const maxHalfEdgeCount: c_int = 2 * c.B3_MAX_HULL_EDGES;
    if (builder.finalHalfEdgeCount > maxHalfEdgeCount) {
        c.b3Log("hull final half edge count of %d exceeds limit of %d", builder.finalHalfEdgeCount, maxHalfEdgeCount);
        c.b3Free(work, sizes.totalBytes);
        return null;
    }

    // Walk lists into temp arrays bounded by hull_max_count, stamping finalIndex on each node so
    // the resolution pass below is O(E + F) instead of O(E^2 + F^2).
    var tempVertices: [hull_max_count]*const QHVertex = undefined;
    var vertexCount: usize = 0;
    var node = builder.vertexList.link.next.?;
    while (node != &builder.vertexList.link) : (node = node.next.?) {
        base.assert(vertexCount < hull_max_count);

        const vertex = vertexOf(node);
        vertex.finalIndex = @intCast(vertexCount);
        tempVertices[vertexCount] = vertex;
        vertexCount += 1;
    }

    // Collect edges in twin-paired order (i, i+1) by stamping each pair as we discover it.
    var tempFaces: [hull_max_count]*const QHFace = undefined;
    var tempEdges: [hull_max_count]*const QHHalfEdge = undefined;
    var faceCount: usize = 0;
    var edgeCount: usize = 0;

    var faceNode = builder.faceList.link.next.?;
    while (faceNode != &builder.faceList.link) : (faceNode = faceNode.next.?) {
        base.assert(faceCount < hull_max_count);

        const face = faceOf(faceNode);
        face.finalIndex = @intCast(faceCount);
        tempFaces[faceCount] = face;
        faceCount += 1;

        var edge = face.edge.?;
        while (true) {
            if (edge.finalIndex < 0) {
                base.assert(edgeCount + 1 < hull_max_count);

                edge.finalIndex = @intCast(edgeCount);
                tempEdges[edgeCount] = edge;
                edgeCount += 1;
                edge.twin.?.finalIndex = @intCast(edgeCount);
                tempEdges[edgeCount] = edge.twin.?;
                edgeCount += 1;
            }
            edge = edge.next.?;
            if (edge == face.edge) break;
        }
    }

    const soaVertexCount: usize = @intCast(c.b3GetHullSoaStride(@intCast(vertexCount)));
    const soaNormalCount: usize = @intCast(c.b3GetHullSoaStride(@intCast(faceCount)));

    // Allocate the hull. Arrays hang off the end.
    var byteCount: usize = c.b3AlignUp8(@sizeOf(HullData));
    const vertexOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8(vertexCount * @sizeOf(c.b3HullVertex));
    const pointOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8(vertexCount * @sizeOf(Vec3));
    const edgeOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8(edgeCount * @sizeOf(c.b3HullHalfEdge));
    const planeOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8(faceCount * @sizeOf(Plane));
    const faceOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8(faceCount * @sizeOf(c.b3HullFace));
    const soaVertexOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8(3 * soaVertexCount * @sizeOf(f32));
    const soaNormalOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8(3 * soaNormalCount * @sizeOf(f32));
    const edgeCosineOffset: i32 = @intCast(byteCount);
    byteCount += c.b3AlignUp8((edgeCount / 2) * @sizeOf(f32));

    const hullMem: [*]u8 = @ptrCast(c.b3Alloc(byteCount).?);
    @memset(hullMem[0..byteCount], 0);
    const hull: *HullData = @ptrCast(@alignCast(hullMem));

    hull.version = c.B3_HULL_VERSION;
    hull.vertexOffset = vertexOffset;
    hull.pointOffset = pointOffset;
    hull.edgeOffset = edgeOffset;
    hull.planeOffset = planeOffset;
    hull.faceOffset = faceOffset;
    hull.soaVertexOffset = soaVertexOffset;
    hull.soaNormalOffset = soaNormalOffset;
    hull.edgeCosineOffset = edgeCosineOffset;

    hull.vertexCount = @intCast(vertexCount);
    hull.edgeCount = @intCast(edgeCount);
    hull.faceCount = @intCast(faceCount);

    hull.byteCount = @intCast(byteCount);

    const vertices = hullArray(c.b3HullVertex, hull, hull.vertexOffset);
    const edges = hullArray(c.b3HullHalfEdge, hull, hull.edgeOffset);
    const faces = hullArray(c.b3HullFace, hull, hull.faceOffset);
    const finalPoints = hullArray(Vec3, hull, hull.pointOffset);
    const planes = hullArray(Plane, hull, hull.planeOffset);
    const soaVertices = hullArray(f32, hull, hull.soaVertexOffset);
    const soaNormals = hullArray(f32, hull, hull.soaNormalOffset);

    const vx = soaVertices;
    const vy = vx + soaVertexCount;
    const vz = vy + soaVertexCount;

    for (0..vertexCount) |index| {
        vertices[index].edge = 0;
        const p = tempVertices[index].position;
        finalPoints[index] = p;

        vx[index] = p.x;
        vy[index] = p.y;
        vz[index] = p.z;
    }

    for (vertexCount..soaVertexCount) |index| {
        vx[index] = vx[0];
        vy[index] = vy[0];
        vz[index] = vz[0];
    }

    for (tempEdges[0..edgeCount], 0..) |edge, index| {
        base.assert(0 <= edge.next.?.finalIndex and edge.next.?.finalIndex <= std.math.maxInt(u8));
        base.assert(0 <= edge.twin.?.finalIndex and edge.twin.?.finalIndex <= std.math.maxInt(u8));
        base.assert(0 <= edge.face.?.finalIndex and edge.face.?.finalIndex <= std.math.maxInt(u8));
        base.assert(0 <= edge.origin.?.finalIndex and edge.origin.?.finalIndex <= std.math.maxInt(u8));

        edges[index].next = @intCast(edge.next.?.finalIndex);
        edges[index].twin = @intCast(edge.twin.?.finalIndex);
        edges[index].face = @intCast(edge.face.?.finalIndex);
        edges[index].origin = @intCast(edge.origin.?.finalIndex);

        vertices[@intCast(edge.origin.?.finalIndex)].edge = @intCast(index);
    }

    const nx = soaNormals;
    const ny = nx + soaNormalCount;
    const nz = ny + soaNormalCount;

    for (tempFaces[0..faceCount], 0..) |face, index| {
        base.assert(0 <= face.edge.?.finalIndex and face.edge.?.finalIndex <= std.math.maxInt(u8));

        faces[index].edge = @intCast(face.edge.?.finalIndex);
        planes[index] = face.plane;

        const n = face.plane.normal;
        nx[index] = n.x;
        ny[index] = n.y;
        nz[index] = n.z;
    }

    for (faceCount..soaNormalCount) |index| {
        nx[index] = 0.0;
        ny[index] = 0.0;
        nz[index] = 0.0;
    }

    // All builder pointers are dead from here on.
    c.b3Free(work, sizes.totalBytes);

    updateHullEdgeCosines(hull);

    updateHullBounds(hull);
    const success = updateHullBulkProperties(hull);
    if (success == false) {
        b3DestroyHull(hull);
        return null;
    }

    if (b3IsValidHull(hull) == false) {
        b3DestroyHull(hull);
        return null;
    }

    hull.hash = 0;
    hull.hash = c.b3Hash64NonZero(@ptrCast(hull), hull.byteCount);

    return hull;
}

pub export fn b3CloneHull(hull: ?*const HullData) ?*HullData {
    const source = hull orelse return null;
    if (b3IsValidHull(source) == false) return null;

    return copyHull(source);
}

pub export fn b3HashHullData(hull: *const HullData) u64 {
    return hull.hash;
}

pub export fn b3CompareHullData(hull1: *const HullData, hull2: *const HullData) bool {
    if (hull1 == hull2) return true;

    if (hull1.byteCount != hull2.byteCount) return false;

    return std.mem.eql(u8, hullBytes(hull1), hullBytes(hull2));
}

// Hull identity covers every byte, so the structs carry explicit padding. These lock
// the layout, re-audit padding if a size changes.
comptime {
    std.debug.assert(@sizeOf(HullData) == 152);
    std.debug.assert(@sizeOf(c.b3BoxHull) == 696);
}

/// hull.h's HEADER_MODE b3HullMap, implemented here as hull.c's IMPLEMENTATION_MODE did.
const HullMap = verstable.MapOf(c.b3HullMap, c.b3HullMap_itr, b3HashHullData, b3CompareHullData);

comptime {
    @export(&HullMap.init, .{ .name = "b3HullMap_init" });
    @export(&HullMap.initClone, .{ .name = "b3HullMap_init_clone" });
    @export(&HullMap.size, .{ .name = "b3HullMap_size" });
    @export(&HullMap.bucketCount, .{ .name = "b3HullMap_bucket_count" });
    @export(&HullMap.isEnd, .{ .name = "b3HullMap_is_end" });
    @export(&HullMap.insert, .{ .name = "b3HullMap_insert" });
    @export(&HullMap.getOrInsert, .{ .name = "b3HullMap_get_or_insert" });
    @export(&HullMap.get, .{ .name = "b3HullMap_get" });
    @export(&HullMap.eraseItrRaw, .{ .name = "b3HullMap_erase_itr_raw" });
    @export(&HullMap.erase, .{ .name = "b3HullMap_erase" });
    @export(&HullMap.next, .{ .name = "b3HullMap_next" });
    @export(&HullMap.reserve, .{ .name = "b3HullMap_reserve" });
    @export(&HullMap.shrink, .{ .name = "b3HullMap_shrink" });
    @export(&HullMap.first, .{ .name = "b3HullMap_first" });
    @export(&HullMap.clear, .{ .name = "b3HullMap_clear" });
    @export(&HullMap.cleanup, .{ .name = "b3HullMap_cleanup" });
}

/// Total map allocation in bytes, excluding the stored hull data
pub export fn b3HullMapByteCount(map: *c.b3HullMap) usize {
    // The map owns a combined bucket and metadata allocation, valid only when buckets exist
    var byteCount: usize = @sizeOf(c.b3HullMap);
    if (HullMap.bucketCount(map) > 0) {
        byteCount += HullMap.totalAllocSize(map);
    }
    return byteCount;
}

pub export fn b3CloneAndTransformHull(original: ?*const HullData, transform: Transform, scale: Vec3) ?*HullData {
    const source = original orelse return null;
    if (b3IsValidHull(source) == false) return null;

    const hull = copyHull(source);

    const safeScale = c.b3SafeScale(scale);

    const edges = hullArray(c.b3HullHalfEdge, hull, hull.edgeOffset);
    const faces = c.b3GetHullFaces(hull);
    const faceCount: usize = @intCast(hull.faceCount);
    const vertexCount: usize = @intCast(hull.vertexCount);

    if (safeScale.x * safeScale.y * safeScale.z < 0.0) {
        // Reflected: reverse edge winding for each face.
        for (0..faceCount) |i| {
            const startEdgeIndex: c_int = faces[i].edge;
            var currentEdgeIndex = startEdgeIndex;
            var prevEdgeIndex = null_index;

            while (true) {
                const edge = &edges[@intCast(currentEdgeIndex)];

                if (edge.next == startEdgeIndex) {
                    prevEdgeIndex = currentEdgeIndex;
                    break;
                }

                currentEdgeIndex = edge.next;
                if (currentEdgeIndex == startEdgeIndex) break;
            }

            base.assert(prevEdgeIndex != null_index);

            currentEdgeIndex = startEdgeIndex;

            while (true) {
                const edge = &edges[@intCast(currentEdgeIndex)];
                const nextIndex = edge.next;
                edge.next = @truncate(@as(c_uint, @bitCast(prevEdgeIndex)));

                if (currentEdgeIndex < edge.twin) {
                    const twin = &edges[edge.twin];
                    std.mem.swap(u8, &edge.origin, &twin.origin);
                }

                prevEdgeIndex = currentEdgeIndex;
                currentEdgeIndex = nextIndex;
                if (currentEdgeIndex == startEdgeIndex) break;
            }
        }

        const vertices = hullArray(c.b3HullVertex, hull, hull.vertexOffset);

        for (vertices[0..vertexCount]) |*vertex| {
            vertex.edge = edges[vertex.edge].twin;
        }
    }

    const matrix = c.b3MakeMatrixFromQuat(transform.q);
    const points = hullArray(Vec3, hull, hull.pointOffset);

    const soaVertexCount: usize = @intCast(c.b3GetHullSoaStride(hull.vertexCount));
    const vx = hullArray(f32, hull, hull.soaVertexOffset);
    const vy = vx + soaVertexCount;
    const vz = vy + soaVertexCount;

    for (0..vertexCount) |i| {
        const p = c.b3Add(c.b3MulMV(matrix, c.b3Mul(safeScale, points[i])), transform.p);
        points[i] = p;
        vx[i] = p.x;
        vy[i] = p.y;
        vz[i] = p.z;
    }

    for (vertexCount..soaVertexCount) |i| {
        vx[i] = vx[0];
        vy[i] = vy[0];
        vz[i] = vz[0];
    }

    const planes = hullArray(Plane, hull, hull.planeOffset);
    const soaNormalCount: usize = @intCast(c.b3GetHullSoaStride(hull.faceCount));
    const nx = hullArray(f32, hull, hull.soaNormalOffset);
    const ny = nx + soaNormalCount;
    const nz = ny + soaNormalCount;

    for (0..faceCount) |i| {
        var count: c_int = 0;
        var centroid = c.b3Vec3_zero;
        var normal = c.b3Vec3_zero;

        const startEdgeIndex: u8 = faces[i].edge;
        var currentEdgeIndex = startEdgeIndex;

        const startEdge = &edges[currentEdgeIndex];
        base.assert(startEdge.face == i);
        base.assert(startEdge.origin < vertexCount);

        const origin = points[startEdge.origin];

        while (true) {
            const edge = &edges[currentEdgeIndex];
            const twin = &edges[edge.twin];
            base.assert(twin.twin == currentEdgeIndex);

            const v1 = c.b3Sub(points[edge.origin], origin);
            const v2 = c.b3Sub(points[twin.origin], origin);

            count += 1;
            centroid = c.b3Add(centroid, v1);
            normal.x += (v1.y - v2.y) * (v1.z + v2.z);
            normal.y += (v1.z - v2.z) * (v1.x + v2.x);
            normal.z += (v1.x - v2.x) * (v1.y + v2.y);

            currentEdgeIndex = edge.next;
            if (currentEdgeIndex == startEdgeIndex) break;
        }

        base.assert(count > 0);
        centroid = c.b3MulSV(1.0 / @as(f32, @floatFromInt(count)), centroid);
        centroid = c.b3Add(centroid, origin);

        const area = c.b3Length(normal);
        base.assert(area > 0.0);
        normal = c.b3MulSV(1.0 / area, normal);

        planes[i] = c.b3MakePlaneFromNormalAndPoint(normal, centroid);

        nx[i] = normal.x;
        ny[i] = normal.y;
        nz[i] = normal.z;
    }

    for (faceCount..soaNormalCount) |i| {
        nx[i] = 0.0;
        ny[i] = 0.0;
        nz[i] = 0.0;
    }

    updateHullEdgeCosines(hull);

    updateHullBounds(hull);
    const success = updateHullBulkProperties(hull);
    if (success == false) {
        c.b3Free(hull, @intCast(source.byteCount));
        return null;
    }

    // Must ensure the hash is 0 so it doesn't contribute to itself.
    hull.hash = 0;
    hull.hash = c.b3Hash64NonZero(@ptrCast(hull), hull.byteCount);

    return hull;
}

pub export fn b3DestroyHull(hull: ?*HullData) void {
    const h = hull orelse return;
    c.b3Free(h, @intCast(h.byteCount));
}

pub export fn b3ComputeHullMass(shape: *const HullData, density: f32) c.b3MassData {
    return .{
        .mass = density * shape.volume,
        .center = shape.center,
        // Inertia about the center of mass
        .inertia = c.b3MulSM(density, shape.centralInertia),
    };
}

pub export fn b3ComputeHullAABB(shape: *const HullData, transform: Transform) c.b3AABB {
    return c.b3AABB_Transform(transform, shape.aabb);
}

pub export fn b3ComputeSweptHullAABB(shape: *const HullData, xf1: Transform, xf2: Transform) c.b3AABB {
    const aabb1 = c.b3AABB_Transform(xf1, shape.aabb);
    const aabb2 = c.b3AABB_Transform(xf2, shape.aabb);
    return c.b3AABB_Union(aabb1, aabb2);
}

/// The hull's points as a GJK proxy.
fn hullProxy(shape: *const HullData) c.b3ShapeProxy {
    return .{ .points = c.b3GetHullPoints(shape), .count = shape.vertexCount, .radius = 0.0 };
}

pub export fn b3OverlapHull(shape: *const HullData, shapeTransform: Transform, proxy: *const c.b3ShapeProxy) bool {
    const input: c.b3DistanceInput = .{
        .proxyA = hullProxy(shape),
        .proxyB = proxy.*,
        .transform = c.b3InvMulTransforms(shapeTransform, c.b3Transform_identity),
        .useRadii = true,
    };

    var cache: c.b3SimplexCache = .{};
    const output = c.b3ShapeDistance(&input, &cache, null, 0);
    return output.distance < overlapSlop();
}

pub export fn b3RayCastHull(shape: *const HullData, input: *const c.b3RayCastInput) CastOutput {
    if (build_options.assert) base.assert(c.b3IsValidRay(input));
    var output: CastOutput = .{};

    var lower: f32 = 0.0;
    var upper = input.maxFraction;
    var bestFace = null_index;

    const planes = c.b3GetHullPlanes(shape);

    var faceIndex: c_int = 0;
    while (faceIndex < shape.faceCount) : (faceIndex += 1) {
        const plane = planes[@intCast(faceIndex)];

        const distance = plane.offset - c.b3Dot(plane.normal, input.origin);
        const denominator = c.b3Dot(plane.normal, input.translation);

        if (denominator == 0.0) {
            if (distance < 0.0) return output;
        } else {
            const fraction = distance / denominator;

            if (denominator < 0.0) {
                if (fraction > lower) {
                    bestFace = faceIndex;
                    lower = fraction;
                }
            } else {
                if (fraction < upper) {
                    upper = fraction;
                }
            }

            if (upper < lower) return output;
        }
    }

    if (bestFace >= 0) {
        output.point = c.b3Add(input.origin, c.b3MulSV(lower, input.translation));
        output.normal = planes[@intCast(bestFace)].normal;
        output.fraction = lower;
        output.hit = true;
    } else {
        output.point = input.origin;
        output.hit = true;
    }

    return output;
}

pub export fn b3ShapeCastHull(shape: *const HullData, input: *const c.b3ShapeCastInput) CastOutput {
    const pairInput: c.b3ShapeCastPairInput = .{
        .proxyA = hullProxy(shape),
        .proxyB = input.proxy,
        .transform = c.b3Transform_identity,
        .translationB = input.translation,
        .maxFraction = input.maxFraction,
        .canEncroach = input.canEncroach,
    };

    return c.b3ShapeCast(&pairInput);
}

pub export fn b3CollideMoverAndHull(result: *c.b3PlaneResult, shape: *const HullData, mover: *const c.b3Capsule) c_int {
    const distanceInput: c.b3DistanceInput = .{
        .proxyA = hullProxy(shape),
        .proxyB = .{ .points = &mover.center1, .count = 2, .radius = mover.radius },
        .transform = c.b3Transform_identity,
        .useRadii = false,
    };

    const totalRadius = mover.radius;

    var cache: c.b3SimplexCache = .{};
    const distanceOutput = c.b3ShapeDistance(&distanceInput, &cache, null, 0);

    if (distanceOutput.distance == 0.0) {
        // I could handle deep overlap on hulls, but there is no reasonable solution for
        // deep overlap on meshes. So if someone converted a hull to a mesh there would be
        // different behavior. So I think there is not a good reason to handle deep overlap
        // on hulls.
        return 0;
    }

    if (distanceOutput.distance <= totalRadius) {
        const plane: Plane = .{ .normal = distanceOutput.normal, .offset = totalRadius - distanceOutput.distance };
        result.* = .{ .plane = plane, .point = distanceOutput.pointA, .triangleIndex = 0, .childIndex = 0, .materialIndex = 0 };
        return 1;
    }

    return 0;
}

pub export fn b3ComputeHullExtent(hull: *const HullData, origin: Vec3) c.b3ShapeExtent {
    const points = c.b3GetHullPoints(hull);

    var extent: c.b3ShapeExtent = .{ .minExtent = hull.innerRadius, .maxExtent = c.b3Vec3_zero };
    for (points[0..@intCast(hull.vertexCount)]) |point| {
        extent.maxExtent = c.b3Max(extent.maxExtent, c.b3Abs(c.b3Sub(point, origin)));
    }

    return extent;
}

pub export fn b3ComputeHullProjectedArea(hull: *const HullData, direction: Vec3) f32 {
    var area: f32 = 0.0;

    const hullFaces = c.b3GetHullFaces(hull);
    const hullEdges = c.b3GetHullEdges(hull);
    const hullPoints = c.b3GetHullPoints(hull);

    for (hullFaces[0..@intCast(hull.faceCount)]) |face| {
        const baseEdge = face.edge;
        var edge = hullEdges[baseEdge];
        const p1 = hullPoints[edge.origin];

        var edgeIndex = edge.next;
        edge = hullEdges[edgeIndex];
        var p2 = hullPoints[edge.origin];

        edgeIndex = edge.next;

        while (true) {
            edge = hullEdges[edgeIndex];
            const p3 = hullPoints[edge.origin];

            const e1 = c.b3Sub(p2, p1);
            const e2 = c.b3Sub(p3, p1);
            const n = c.b3Cross(e1, e2);
            const a = c.b3Dot(n, direction);
            area += c.b3MaxFloat(a, 0.0);

            p2 = p3;
            edgeIndex = edge.next;
            if (edgeIndex == baseEdge) break;
        }
    }

    return 0.5 * area;
}

/// Constant template box (vertex/edge/face/topology). b3MakeTransformedBoxHull copies and
/// fills in the runtime-dependent fields (boxPoints, boxPlanes, aabb, mass properties, hash).
const box_hull_template: c.b3BoxHull = blk: {
    var box: c.b3BoxHull = .{};
    box.base.version = c.B3_HULL_VERSION;
    box.base.byteCount = @sizeOf(c.b3BoxHull);
    box.base.hash = 0;
    box.base.vertexCount = 8;
    box.base.edgeCount = 24;
    box.base.faceCount = 6;
    box.base.vertexOffset = @offsetOf(c.b3BoxHull, "boxVertices");
    box.base.pointOffset = @offsetOf(c.b3BoxHull, "boxPoints");
    box.base.edgeOffset = @offsetOf(c.b3BoxHull, "boxEdges");
    box.base.planeOffset = @offsetOf(c.b3BoxHull, "boxPlanes");
    box.base.faceOffset = @offsetOf(c.b3BoxHull, "boxFaces");
    box.base.soaVertexOffset = @offsetOf(c.b3BoxHull, "vx");
    box.base.soaNormalOffset = @offsetOf(c.b3BoxHull, "nx");
    box.base.edgeCosineOffset = @offsetOf(c.b3BoxHull, "edgeCosines");

    for (&box.boxVertices, [8]u8{ 8, 1, 0, 9, 13, 3, 5, 11 }) |*vertex, edge| {
        vertex.edge = edge;
    }

    // { next, twin, origin, face }
    const edges = [24][4]u8{
        .{ 2, 1, 2, 0 },   .{ 17, 0, 1, 5 },  .{ 4, 3, 1, 0 },   .{ 20, 2, 5, 3 },
        .{ 6, 5, 5, 0 },   .{ 23, 4, 6, 4 },  .{ 0, 7, 6, 0 },   .{ 18, 6, 2, 2 },
        .{ 10, 9, 0, 1 },  .{ 21, 8, 3, 5 },  .{ 12, 11, 3, 1 }, .{ 16, 10, 7, 2 },
        .{ 14, 13, 7, 1 }, .{ 19, 12, 4, 4 }, .{ 8, 15, 4, 1 },  .{ 22, 14, 0, 3 },
        .{ 7, 17, 3, 2 },  .{ 9, 16, 2, 5 },  .{ 11, 19, 6, 2 }, .{ 5, 18, 7, 4 },
        .{ 15, 21, 1, 3 }, .{ 1, 20, 0, 5 },  .{ 3, 23, 4, 3 },  .{ 13, 22, 5, 4 },
    };
    for (&box.boxEdges, edges) |*edge, e| {
        edge.* = .{ .next = e[0], .twin = e[1], .origin = e[2], .face = e[3] };
    }

    for (&box.boxFaces, [6]u8{ 0, 8, 16, 20, 19, 21 }) |*face, edge| {
        face.edge = edge;
    }

    break :blk box;
};

pub export fn b3MakeTransformedBoxHull(hx: f32, hy: f32, hz: f32, transform: Transform) c.b3BoxHull {
    if (build_options.assert) base.assert(c.b3IsValidTransform(transform));

    var boxHull = box_hull_template;

    const minH = 0.2 * linearSlop();
    const h = c.b3Max(.{ .x = minH, .y = minH, .z = minH }, .{ .x = hx, .y = hy, .z = hz });

    boxHull.base.aabb = c.b3AABB_Transform(transform, .{ .lowerBound = c.b3Neg(h), .upperBound = h });
    boxHull.base.surfaceArea = 8.0 * (h.x * h.y + h.x * h.z + h.y * h.z);
    boxHull.base.volume = 8.0 * h.x * h.y * h.z;
    boxHull.base.innerRadius = c.b3MinFloat(h.x, c.b3MinFloat(h.y, h.z));
    boxHull.base.center = transform.p;

    const boxInertia = c.b3BoxInertia(boxHull.base.volume, c.b3Neg(h), h);
    boxHull.base.centralInertia = c.b3RotateInertia(transform.q, boxInertia);

    const lower = c.b3Neg(h);
    const upper = h;

    boxHull.boxPlanes[0] = c.b3TransformPlane(transform, c.b3MakePlaneFromNormalAndPoint(c.b3Neg(c.b3Vec3_axisX), lower));
    boxHull.boxPlanes[1] = c.b3TransformPlane(transform, c.b3MakePlaneFromNormalAndPoint(c.b3Vec3_axisX, upper));
    boxHull.boxPlanes[2] = c.b3TransformPlane(transform, c.b3MakePlaneFromNormalAndPoint(c.b3Neg(c.b3Vec3_axisY), lower));
    boxHull.boxPlanes[3] = c.b3TransformPlane(transform, c.b3MakePlaneFromNormalAndPoint(c.b3Vec3_axisY, upper));
    boxHull.boxPlanes[4] = c.b3TransformPlane(transform, c.b3MakePlaneFromNormalAndPoint(c.b3Neg(c.b3Vec3_axisZ), lower));
    boxHull.boxPlanes[5] = c.b3TransformPlane(transform, c.b3MakePlaneFromNormalAndPoint(c.b3Vec3_axisZ, upper));

    boxHull.boxPoints[0] = c.b3TransformPoint(transform, .{ .x = h.x, .y = h.y, .z = h.z });
    boxHull.boxPoints[1] = c.b3TransformPoint(transform, .{ .x = -h.x, .y = h.y, .z = h.z });
    boxHull.boxPoints[2] = c.b3TransformPoint(transform, .{ .x = -h.x, .y = -h.y, .z = h.z });
    boxHull.boxPoints[3] = c.b3TransformPoint(transform, .{ .x = h.x, .y = -h.y, .z = h.z });
    boxHull.boxPoints[4] = c.b3TransformPoint(transform, .{ .x = h.x, .y = h.y, .z = -h.z });
    boxHull.boxPoints[5] = c.b3TransformPoint(transform, .{ .x = -h.x, .y = h.y, .z = -h.z });
    boxHull.boxPoints[6] = c.b3TransformPoint(transform, .{ .x = -h.x, .y = -h.y, .z = -h.z });
    boxHull.boxPoints[7] = c.b3TransformPoint(transform, .{ .x = h.x, .y = -h.y, .z = -h.z });

    // SOA. Normal lanes 6 and 7 stay 0 from the template.
    for (boxHull.boxPoints, 0..) |p, i| {
        boxHull.vx[i] = p.x;
        boxHull.vy[i] = p.y;
        boxHull.vz[i] = p.z;
    }

    for (boxHull.boxPlanes, 0..) |plane, i| {
        boxHull.nx[i] = plane.normal.x;
        boxHull.ny[i] = plane.normal.y;
        boxHull.nz[i] = plane.normal.z;
    }

    // Must ensure the hash is 0 so it doesn't contribute to itself.
    boxHull.base.hash = 0;
    boxHull.base.hash = c.b3Hash64NonZero(@ptrCast(&boxHull.base), boxHull.base.byteCount);

    return boxHull;
}

pub export fn b3MakeCubeHull(halfWidth: f32) c.b3BoxHull {
    return b3MakeBoxHull(halfWidth, halfWidth, halfWidth);
}

pub export fn b3MakeOffsetBoxHull(hx: f32, hy: f32, hz: f32, offset: Vec3) c.b3BoxHull {
    const transform: Transform = .{ .p = offset, .q = c.b3Quat_identity };
    return b3MakeTransformedBoxHull(hx, hy, hz, transform);
}

pub export fn b3MakeBoxHull(hx: f32, hy: f32, hz: f32) c.b3BoxHull {
    return b3MakeTransformedBoxHull(hx, hy, hz, c.b3Transform_identity);
}

pub export fn b3ScaleBox(halfWidths: *Vec3, transform: *Transform, postScale: Vec3, minHalfWidth: f32) void {
    if (build_options.assert) base.assert(c.b3IsValidFloat(minHalfWidth) and minHalfWidth > 0.0);

    var q = transform.q;

    if (postScale.x < 0.0 or postScale.y < 0.0 or postScale.z < 0.0) {
        // todo this might be unnecessary if rotation is identity
        // todo compare with polar decomposition (much more expensive)
        var m = c.b3MakeMatrixFromQuat(q);
        m.cx.x *= postScale.x;
        m.cy.x *= postScale.x;
        m.cz.x *= postScale.x;
        m.cx.y *= postScale.y;
        m.cy.y *= postScale.y;
        m.cz.y *= postScale.y;
        m.cx.z *= postScale.z;
        m.cy.z *= postScale.z;
        m.cz.z *= postScale.z;
        m.cx = c.b3Normalize(m.cx);
        m.cy = c.b3Normalize(m.cy);
        m.cz = c.b3Normalize(m.cz);
        m.cx = if (postScale.x < 0.0) c.b3Neg(m.cx) else m.cx;
        m.cy = if (postScale.y < 0.0) c.b3Neg(m.cy) else m.cy;
        m.cz = if (postScale.z < 0.0) c.b3Neg(m.cz) else m.cz;
        q = c.b3MakeQuatFromMatrix(&m);
    }

    const absScale = c.b3Abs(postScale);

    const h = halfWidths.*;
    const p1 = c.b3Mul(absScale, c.b3RotateVector(q, c.b3Neg(h)));
    const p2 = c.b3Mul(absScale, c.b3RotateVector(q, h));

    const localP1 = c.b3InvRotateVector(q, p1);
    const localP2 = c.b3InvRotateVector(q, p2);

    const lower = c.b3Min(localP1, localP2);
    const upper = c.b3Max(localP1, localP2);

    const scaledHalfWidth = c.b3MulSV(0.5, c.b3Sub(upper, lower));

    const mLimit: Vec3 = .{ .x = minHalfWidth, .y = minHalfWidth, .z = minHalfWidth };
    halfWidths.* = c.b3Max(scaledHalfWidth, mLimit);
    transform.p = c.b3Mul(postScale, transform.p);
    transform.q = q;
}

// todo use new hull scaling technique
pub export fn b3MakeScaledBoxHull(halfWidths: Vec3, transform: Transform, postScale: Vec3) c.b3BoxHull {
    if (build_options.assert) base.assert(c.b3IsValidTransform(transform));

    var h = halfWidths;
    var xf = transform;
    b3ScaleBox(&h, &xf, postScale, 4.0 * linearSlop());
    return b3MakeTransformedBoxHull(h.x, h.y, h.z, xf);
}

// 2D hull (Andrew's monotone chain)

const Point2D = c.b3Point2D;

/// cross(b - a, p - a)
fn cross2D(a: c.b3Vec2, b: c.b3Vec2, p: c.b3Vec2) f32 {
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
}

/// Iteratively remove the vertices contributing the least area.
pub export fn b3SimplifyHull2D(hull: [*]Point2D, count1: c_int, target: c_int) c_int {
    base.assert(target >= 3);

    if (count1 <= 3) return count1;

    const slop = linearSlop();
    const areaTol = 0.25 * slop * slop;
    var count2: usize = @intCast(count1);

    while (true) {
        var minArea = flt_max;
        var minIndex: usize = 0;

        for (0..count2) |i| {
            const prev = (i + count2 - 1) % count2;
            const next = (i + 1) % count2;
            const area = cross2D(hull[prev].p, hull[i].p, hull[next].p);

            if (area + areaTol < minArea) {
                minArea = area;
                minIndex = i;
            }
        }

        if (count2 <= 3 or (minArea > areaTol and count2 <= target)) break;

        count2 -= 1;
        if (minIndex < count2) {
            std.mem.copyForwards(Point2D, hull[minIndex..count2], hull[minIndex + 1 .. count2 + 1]);
        }
    }

    return @intCast(count2);
}

/// Comparator for sorting points for the 2D hull.
fn isPoint2DLess(a: *const Point2D, b: *const Point2D) bool {
    if (a.p.x != b.p.x) return a.p.x < b.p.x;

    if (a.p.y != b.p.y) return a.p.y < b.p.y;

    return a.originalIndex < b.originalIndex;
}

fn isOriginalIndexLess(a: *const Point2D, b: *const Point2D) bool {
    return a.originalIndex < b.originalIndex;
}

/// Welds points that have been sorted O(n) time
fn weld2D(pts: [*]Point2D, count1: usize) usize {
    if (count1 <= 1) return count1;

    const slop = 0.25 * linearSlop();
    const tolSqr = slop * slop;

    var count2: usize = 1;
    var baseIndex: usize = 0;
    for (1..count1) |i| {
        const distanceSqr = c.b3DistanceSquared2(pts[i].p, pts[baseIndex].p);
        if (distanceSqr < tolSqr) {
            if (pts[i].originalIndex < pts[baseIndex].originalIndex) {
                pts[baseIndex] = pts[i];
            }
        } else {
            pts[count2] = pts[i];
            baseIndex = count2;
            count2 += 1;
        }
    }

    return count2;
}

/// Only merge points that line up exactly.
fn mergeExact2D(pts: [*]Point2D, count1: usize) usize {
    const separationTol = linearSlop();

    var count2: usize = 0;
    for (0..count1) |i| {
        const point = pts[i];
        if (count2 > 0 and pts[count2 - 1].p.x == point.p.x and pts[count2 - 1].p.y == point.p.y) {
            if (point.separation < pts[count2 - 1].separation - separationTol) {
                pts[count2 - 1] = point;
            }
        } else {
            pts[count2] = point;
            count2 += 1;
        }
    }

    return count2;
}

/// Andrew's monotone chain convex hull algorithm
/// hull must have space for 2 * count1 points
pub export fn b3Hull2D(pts: [*]Point2D, count: c_int, hull: [*]Point2D, flags: c_int) c_int {
    if (count <= 0) return 0;

    qsort(Point2D, pts[0..@intCast(count)], isPoint2DLess);

    const count1 = if ((flags & c.b3_hull2DExactMerge) != 0)
        mergeExact2D(pts, @intCast(count))
    else
        weld2D(pts, @intCast(count));

    const keepCollinear = (flags & c.b3_hull2DKeepCollinear) != 0;

    var count2: usize = 0;
    if (count1 <= 2) {
        for (0..count1) |i| {
            hull[i] = pts[i];
        }

        count2 = count1;
    } else {
        for (0..count1) |i| {
            while (count2 >= 2) {
                const area = cross2D(hull[count2 - 2].p, hull[count2 - 1].p, pts[i].p);
                if (area > 0.0 or (keepCollinear and area == 0.0)) break;

                count2 -= 1;
            }

            hull[count2] = pts[i];
            count2 += 1;
        }

        const lowerCount = count2 + 1;
        var lowerIndex: isize = @as(isize, @intCast(count2)) - 2;

        var i: isize = @as(isize, @intCast(count1)) - 2;
        while (i >= 0) : (i -= 1) {
            const point = pts[@intCast(i)];
            if (lowerIndex >= 0 and hull[@intCast(lowerIndex)].p.x == point.p.x and hull[@intCast(lowerIndex)].p.y == point.p.y) {
                lowerIndex -= 1;
                if (i > 0) continue;
            }

            while (count2 >= lowerCount) {
                const area = cross2D(hull[count2 - 2].p, hull[count2 - 1].p, point.p);
                if (area > 0.0 or (keepCollinear and area == 0.0)) break;

                count2 -= 1;
            }

            hull[count2] = point;
            count2 += 1;
        }

        count2 -= 1;
    }

    if ((flags & c.b3_hull2DIndexOrder) != 0) {
        qsort(Point2D, hull[0..count2], isOriginalIndexLess);
    }

    return @intCast(count2);
}

/// QSORT from src/qsort.h: Sedgewick's quicksort with insertion sort below 16 items.
/// Not stable, so the exact sequence of compares and swaps decides the order of ties.
fn qsort(comptime T: type, items: []T, comptime less: fn (*const T, *const T) bool) void {
    const Sorter = struct {
        items: []T,

        fn lessAt(s: @This(), i: usize, j: usize) bool {
            return less(&s.items[i], &s.items[j]);
        }

        fn swap(s: @This(), i: usize, j: usize) void {
            std.mem.swap(T, &s.items[i], &s.items[j]);
        }

        /// Q_SORT3: order three items.
        fn sort3(s: @This(), a1: usize, a2: usize, a3: usize) void {
            if (s.lessAt(a2, a1)) {
                if (s.lessAt(a3, a2)) {
                    s.swap(a1, a3);
                } else {
                    s.swap(a1, a2);
                    if (s.lessAt(a3, a2)) s.swap(a2, a3);
                }
            } else if (s.lessAt(a3, a2)) {
                s.swap(a2, a3);
                if (s.lessAt(a2, a1)) s.swap(a1, a2);
            }
        }
    };

    if (items.len <= 1) return;

    const thresh = 16;
    const s: Sorter = .{ .items = items };
    var l: usize = 0;
    var r: usize = items.len - 1;
    var sp: usize = 0;
    var stack: [32]struct { l: usize, r: usize } = undefined;

    while (true) {
        if (r - l + 1 >= thresh) {
            // Q_PARTITION. The middle element, not to be confused with the median.
            const m = l + ((r - l) >> 1);
            // Reorder the second, the middle, and the last items, then place the median first.
            s.sort3(l + 1, m, r);
            s.swap(l, m);

            // Partition [l+2, r-1] around the median in l.
            var i = l + 1;
            var j = r;
            while (true) {
                i += 1;
                while (s.lessAt(i, l)) i += 1;
                j -= 1;
                while (s.lessAt(l, j)) j -= 1;
                if (i >= j) break;
                s.swap(i, j);
            }
            // Compensate for the i==j case, put the median in its final place and leave it out.
            i = j + 1;
            s.swap(l, j);
            j -= 1;

            // Q_SUBFILES on [l, j] and [i, r], the larger one first.
            const l1, const r1, const l2, const r2 = if (j - l >= r - i) .{ l, j, i, r } else .{ i, r, l, j };
            if (l2 == r2) {
                // A single element second subfile needs no further processing.
                l = l1;
                r = r1;
            } else {
                // Push the larger subfile and process the smaller one next.
                stack[sp] = .{ .l = l1, .r = r1 };
                sp += 1;
                l = l2;
                r = r2;
            }
        } else {
            // Q_INSERTION_SORT
            var i = l + 1;
            while (i <= r) : (i += 1) {
                var j = i;
                while (j > l and s.lessAt(j, j - 1)) : (j -= 1) s.swap(j, j - 1);
            }

            // Pop subfiles from the stack, until it gets empty.
            if (sp == 0) break;
            sp -= 1;
            l = stack[sp].l;
            r = stack[sp].r;
        }
    }
}

test "qsort orders like a sort: isPoint2DLess is a total order on distinct originalIndex" {
    var prng = std.Random.DefaultPrng.init(7);
    const random = prng.random();
    var pts: [300]Point2D = undefined;
    for (&pts, 0..) |*point, i| {
        // Few distinct coordinates, so ties fall through to originalIndex.
        point.* = .{ .p = .{ .x = @floatFromInt(random.intRangeAtMost(i32, 0, 9)), .y = @floatFromInt(random.intRangeAtMost(i32, 0, 3)) }, .originalIndex = @intCast(i) };
    }
    random.shuffle(Point2D, &pts);
    const lessThan = struct {
        fn f(_: void, a: Point2D, b: Point2D) bool {
            return isPoint2DLess(&a, &b);
        }
    }.f;
    for ([_]usize{ 0, 1, 2, 15, 16, 17, 40, 300 }) |n| {
        var got = pts;
        var want = pts;
        qsort(Point2D, got[0..n], isPoint2DLess);
        std.mem.sort(Point2D, want[0..n], {}, lessThan);
        for (got[0..n], want[0..n]) |g, w| try std.testing.expectEqual(w.originalIndex, g.originalIndex);
    }
}
