//! Port of src/mesh.c: triangle mesh creation (vertex welding, BVH build,
//! DFS triangle sort, edge angles and vertex rings for ghost collisions) and
//! the mesh queries (overlap, ray cast, shape cast, mover, AABB query).
//!
//! The mesh is one blob (b3MeshData) with its arrays at byte offsets. The BVH
//! nodes are b3MeshNode, whose bitfield union translate-c cannot render, so
//! its layout is restated here as MeshNode.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const verstable = @import("verstable.zig");
const c = base.c;

const Vec3 = c.b3Vec3;
const AABB = c.b3AABB;
const MeshData = c.b3MeshData;
const MeshTriangle = c.b3MeshTriangle;

const bin_count = 8;
const desired_triangles_per_leaf = 4;
const leaf_node = 3;
const maximum_triangles_per_leaf = 8;
const mesh_stack_size = 256;
/// Stride larger than this likely indicates stride is uninitialized memory.
const max_stride = 4096;
/// f32 so 127.0f / B3_PI rounds as the C's float division does.
const edge_angle_steps: f32 = 127.0;
const flt_max = std.math.floatMax(f32);
/// B3_BIN_COUNT * ( 1.0f - FLT_EPSILON ), in float.
const bin_scale: f32 = @as(f32, bin_count) * (1.0 - std.math.floatEps(f32));

// constants.h's B3_LINEAR_SLOP calls b3GetLengthUnitsPerMeter() at run time.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

/// container.h's b3DeclareArray( T ) for the types mesh.c declares locally.
fn DynArray(comptime T: type) type {
    return extern struct { data: [*c]T = null, count: c_int = 0, capacity: c_int = 0 };
}

/// B3_ALLOC( T, n ) as a slice. b3Alloc(0) is NULL, which becomes an empty slice.
fn alloc(comptime T: type, n: c_int) []T {
    const len: usize = @intCast(n);
    const p = c.b3Alloc(len * @sizeOf(T)) orelse return &.{};
    return @as([*]T, @ptrCast(@alignCast(p)))[0..len];
}

/// B3_FREE( p, T, n ). b3Free ignores NULL, which an empty slice stands for.
fn free(s: anytype) void {
    if (s.len == 0) return;
    c.b3Free(@ptrCast(s.ptr), s.len * @sizeOf(std.meta.Elem(@TypeOf(s))));
}

// ---------------------------------------------------------------------------
// SIMD. translate-c leaves the SSE compare/min/max/shuffle/sqrt intrinsics as
// unresolved externs, so simd_sse2.h's b3V32 and b3FloatW4 helpers that mesh.c
// uses are restated here with the same lane semantics.

// c.b3V32 is this vector only on SSE2; elsewhere simd.h makes it a {x, y, z}
// struct, so the triangle tests go through base's converting wrappers.
const V32 = @Vector(4, f32);
const W4 = c.b3FloatW4;
const zero_v: V32 = @splat(0.0);
const half_v: V32 = @splat(0.5);
const one_v: V32 = @splat(1.0);

/// b3LoadV: { x, y, z, 0 }.
fn loadV(v: Vec3) V32 {
    return .{ v.x, v.y, v.z, 0.0 };
}

fn splatV(x: f32) V32 {
    return @splat(x);
}

/// b3GetV.
fn getV(a: V32, index: c_int) f32 {
    const lanes: [4]f32 = a;
    return lanes[@intCast(index)];
}

/// _mm_min_ps: a < b ? a : b per lane (b when either is NaN).
fn minV(a: V32, b: V32) V32 {
    return @select(f32, a < b, a, b);
}

/// _mm_max_ps: a > b ? a : b per lane.
fn maxV(a: V32, b: V32) V32 {
    return @select(f32, a > b, a, b);
}

/// b3AbsV: Max( 0 - a, a ).
fn absV(a: V32) V32 {
    return maxV(zero_v - a, a);
}

/// b3CrossV: yzx(a) * zxy(b) - zxy(a) * yzx(b), w lanes carried through.
fn crossV(a: V32, b: V32) V32 {
    const yzx = [4]i32{ 1, 2, 0, 3 };
    const zxy = [4]i32{ 2, 0, 1, 3 };
    const yzX1 = @shuffle(f32, a, undefined, yzx);
    const zxY1 = @shuffle(f32, a, undefined, zxy);
    const yzX2 = @shuffle(f32, b, undefined, yzx);
    const zxY2 = @shuffle(f32, b, undefined, zxy);
    return yzX1 * zxY2 - zxY1 * yzX2;
}

/// b3ModifiedCrossV: the cross product with the subtraction made an addition.
fn modifiedCrossV(a: V32, b: V32) V32 {
    const yzx = [4]i32{ 1, 2, 0, 3 };
    const zxy = [4]i32{ 2, 0, 1, 3 };
    const yzX1 = @shuffle(f32, a, undefined, yzx);
    const zxY1 = @shuffle(f32, a, undefined, zxy);
    const yzX2 = @shuffle(f32, b, undefined, yzx);
    const zxY2 = @shuffle(f32, b, undefined, zxy);
    return yzX1 * zxY2 + zxY1 * yzX2;
}

/// b3AllLessEq3V: a <= b in x, y and z.
fn allLessEq3V(a: V32, b: V32) bool {
    const le: [4]bool = a <= b;
    return le[0] and le[1] and le[2];
}

/// b3TestBoundsOverlap (simd.h).
fn testBoundsOverlap(nodeMin1: V32, nodeMax1: V32, nodeMin2: V32, nodeMax2: V32) bool {
    const separation = maxV(nodeMin2 - nodeMax1, nodeMin1 - nodeMax2);
    return allLessEq3V(separation, zero_v);
}

/// b3TestBoundsRayOverlap (simd.h): a ray for edge separation with an AABB (Gino, p80).
fn testBoundsRayOverlap(nodeMin: V32, nodeMax: V32, rayStart: V32, rayDelta: V32) bool {
    // Setup node
    const nodeCenter = half_v * (nodeMin + nodeMax);
    const nodeExtent = nodeMax - nodeCenter;

    // Setup ray
    const start = rayStart - nodeCenter;

    // SAT: Edge separation
    const edgeSeparation = absV(crossV(rayDelta, start)) - modifiedCrossV(absV(rayDelta), nodeExtent);
    return allLessEq3V(edgeSeparation, zero_v);
}

/// b3MinW4 / b3PrimitiveMinW4 under SSE2 (_mm_min_ps).
fn minW4(a: W4, b: W4) W4 {
    return @select(f32, a < b, a, b);
}

/// b3MaxW4 / b3PrimitiveMaxW4 under SSE2 (_mm_max_ps).
fn maxW4(a: W4, b: W4) W4 {
    return @select(f32, a > b, a, b);
}

fn splatW4(x: f32) W4 {
    return @splat(x);
}

/// b3Atan2W4 (simd.h). b3BlendW4( a, b, mask ) is mask ? b : a; b3MulAddW4( a, b, c ) is a + b * c.
fn atan2W4(y: W4, x: W4) W4 {
    const zero: W4 = @splat(0.0);
    const ax = @abs(x);
    const ay = @abs(y);
    const mx = maxW4(ay, ax);
    const mn = minW4(ay, ax);
    const a = mn / mx;

    const s = a * a;
    const cube = s * a;
    const q = s * s;
    var r = splatW4(0.18681418) + splatW4(0.024840285) * q;
    const t = splatW4(-0.094097948) * q - splatW4(0.33213072);
    r = t + r * s;
    r = a + r * cube;

    r = @select(f32, ay > ax, splatW4(1.57079637) - r, r);
    r = @select(f32, x < zero, splatW4(3.14159274) - r, r);
    r = @select(f32, y < zero, -r, r);

    return @select(f32, ax + ay == zero, zero, r);
}

// ---------------------------------------------------------------------------
// BVH nodes and the blob accessors.

/// b3MeshNode (types.h). `data` is the union of asNode { axis : 2, childOffset : 30 }
/// and asLeaf { type : 2, triangleCount : 30 }, low bits first.
const MeshNode = extern struct {
    lowerBound: Vec3,
    data: u32,
    upperBound: Vec3,
    triangleOffset: u32,

    fn isLeaf(node: *const MeshNode) bool {
        return node.data & 3 == leaf_node;
    }

    fn axis(node: *const MeshNode) c_int {
        return @intCast(node.data & 3);
    }

    /// asNode.childOffset, or asLeaf.triangleCount on a leaf.
    fn upperBits(node: *const MeshNode) u32 {
        return node.data >> 2;
    }

    fn triangleCount(node: *const MeshNode) c_int {
        return @intCast(node.data >> 2);
    }
};

comptime {
    std.debug.assert(@sizeOf(MeshNode) == 32);
}

const NodeArray = DynArray(MeshNode);

/// The node array at mesh->nodeOffset, NULL if there is none.
fn meshNodes(mesh: *const MeshData) ?[*]MeshNode {
    if (mesh.nodeOffset == 0) return null;
    return @ptrFromInt(@intFromPtr(mesh) + @as(usize, @intCast(mesh.nodeOffset)));
}

/// b3GetRoot: the first node is the root.
fn getRoot(mesh: *const MeshData) ?*const MeshNode {
    const nodes = meshNodes(mesh) orelse return null;
    return &nodes[0];
}

/// b3GetLeftChild: the left child follows its parent.
fn getLeftChild(node: *const MeshNode) *const MeshNode {
    base.assert(!node.isLeaf());
    return @ptrCast(@as([*]const MeshNode, @ptrCast(node)) + 1);
}

/// b3GetRightChild: we store the offset of the right child relative to its parent.
fn getRightChild(node: *const MeshNode) *const MeshNode {
    base.assert(!node.isLeaf());
    return @ptrCast(@as([*]const MeshNode, @ptrCast(node)) + node.upperBits());
}

/// The b3GetMesh*Write accessors: a mutable array at a blob offset, NULL for offset 0.
fn blobArray(comptime T: type, mesh: *MeshData, offset: c_int) ?[*]T {
    if (offset == 0) return null;
    return @ptrFromInt(@intFromPtr(mesh) + @as(usize, @intCast(offset)));
}

fn getNodeHeight(node: *const MeshNode) c_int {
    if (node.isLeaf()) return 0;

    const leftHeight = getNodeHeight(getLeftChild(node));
    const rightHeight = getNodeHeight(getRightChild(node));
    return 1 + c.b3MaxInt(leftHeight, rightHeight);
}

pub export fn b3GetHeight(mesh: *const MeshData) c_int {
    const root = getRoot(mesh) orelse return 0;
    return getNodeHeight(root);
}

// B3_ENABLE_VALIDATION is 0: the validation-only b3IsValidMesh with its
// b3IsConsistent walk (and b3IsNonDegenerate, b3ValidateSplit) is not ported.
comptime {
    if (c.B3_ENABLE_VALIDATION != 0) @compileError("mesh.zig ports only the B3_ENABLE_VALIDATION == 0 build");
}

pub export fn b3IsValidMesh(meshData: ?*const MeshData) bool {
    const data = meshData orelse return false;
    if (data.version != c.B3_MESH_VERSION) return false;
    if (data.byteCount < @as(c_int, @sizeOf(MeshData))) return false;
    return true;
}

// ---------------------------------------------------------------------------
// Vertex welding.

/// The vertex at index in an array with a byte stride (a multiple of 4, not of 12).
fn getStridedVertex(vertices: [*c]const Vec3, index: c_int, stride: usize) Vec3 {
    const bytes: [*]const u8 = @ptrCast(vertices);
    const vertex: *align(1) const Vec3 = @ptrCast(bytes + @as(usize, @intCast(index)) * stride);
    return vertex.*;
}

/// Node for a vertex linked list.
const VertexNode = extern struct {
    vertexIndex: i32,
    nextNodeIndex: c_int,
};

const VertexMap = verstable.Map(u64, c_int, verstable.hashInteger, verstable.cmprInteger);

const SpatialHash = struct {
    nodes: DynArray(VertexNode),
    vertices: [*c]const Vec3,
    vertexCount: c_int,
    stride: usize,
    vertexMap: VertexMap.Table,
    cellSize: f32,
    tolerance: f32,
};

fn createSpatialHash(h: *SpatialHash, vertices: [*c]const Vec3, vertexCount: c_int, stride: usize, tolerance: f32) void {
    h.vertices = vertices;
    h.vertexCount = vertexCount;
    h.stride = stride;
    h.tolerance = tolerance;
    h.cellSize = 2.0 * tolerance;
    array.createN(&h.nodes, vertexCount);

    VertexMap.init(&h.vertexMap);
    _ = VertexMap.reserve(&h.vertexMap, @intCast(vertexCount));

    base.assert(h.cellSize > 0.0);
}

fn destroySpatialHash(h: *SpatialHash) void {
    VertexMap.cleanup(&h.vertexMap);
    array.destroy(&h.nodes);
}

/// The map key of a grid cell: a boost-style hash combine of the three
/// sign-extended coordinates, wrapping as the C's uint64_t does.
fn cellKey(x: i32, y: i32, z: i32) u64 {
    var key: u64 = 0;
    key ^= @as(u64, @bitCast(@as(i64, x))) +% 0x9e3779b9 +% (key << 6) +% (key >> 2);
    key ^= @as(u64, @bitCast(@as(i64, y))) +% 0x9e3779b9 +% (key << 6) +% (key >> 2);
    key ^= @as(u64, @bitCast(@as(i64, z))) +% 0x9e3779b9 +% (key << 6) +% (key >> 2);
    return key;
}

/// Welding works by bucketing nearby vertices into identical keys in a hash table.
/// Bucketing is done manually with an array.
fn spatialHashFindDuplicate(h: *SpatialHash, currentIndex: i32) i32 {
    base.assert(currentIndex < h.vertexCount);
    const stride = h.stride;
    const vertex = getStridedVertex(h.vertices, currentIndex, stride);
    const cellSize = h.cellSize;
    const tolerance = h.tolerance;

    // Get the grid coordinates for the current vertex
    const baseX: i32 = @intFromFloat(@floor(vertex.x / cellSize));
    const baseY: i32 = @intFromFloat(@floor(vertex.y / cellSize));
    const baseZ: i32 = @intFromFloat(@floor(vertex.z / cellSize));

    // Check the current cell and all 26 neighboring cells (3x3x3 - 1)
    var dx: i32 = -1;
    while (dx <= 1) : (dx += 1) {
        var dy: i32 = -1;
        while (dy <= 1) : (dy += 1) {
            var dz: i32 = -1;
            while (dz <= 1) : (dz += 1) {
                const it = VertexMap.get(&h.vertexMap, cellKey(baseX + dx, baseY + dy, baseZ + dz));
                if (VertexMap.isEnd(it)) continue;

                // Check all vertices in this key
                var nodeIndex = it.data.*.val;
                while (nodeIndex != c.B3_NULL_INDEX) {
                    const node = h.nodes.data[@intCast(nodeIndex)];

                    const existingIndex = node.vertexIndex;
                    base.assert(existingIndex < currentIndex);
                    base.assert(existingIndex < h.vertexCount);

                    const other = getStridedVertex(h.vertices, existingIndex, stride);

                    // IsEqual inlined: check if vertices are within tolerance
                    if (@abs(vertex.x - other.x) <= tolerance and @abs(vertex.y - other.y) <= tolerance and
                        @abs(vertex.z - other.z) <= tolerance)
                    {
                        // Found duplicate
                        return existingIndex;
                    }

                    nodeIndex = node.nextNodeIndex;
                }
            }
        }
    }

    // No duplicate found, add to hash table
    const currentKey = cellKey(baseX, baseY, baseZ);
    const it = VertexMap.get(&h.vertexMap, currentKey);
    if (!VertexMap.isEnd(it)) {
        const node = VertexNode{ .vertexIndex = currentIndex, .nextNodeIndex = it.data.*.val };
        it.data.*.val = h.nodes.count;
        array.push(&h.nodes, node);
    } else {
        const node = VertexNode{ .vertexIndex = currentIndex, .nextNodeIndex = c.B3_NULL_INDEX };
        _ = VertexMap.insert(&h.vertexMap, currentKey, h.nodes.count);
        array.push(&h.nodes, node);
    }

    // Not welded
    return c.B3_NULL_INDEX;
}

const WeldData = struct {
    srcVertices: [*c]const Vec3,
    srcIndices: [*c]const i32,

    dstVertices: [*]Vec3,
    dstIndices: [*]i32,

    vertexCount: c_int,
    indexCount: c_int,
    stride: usize,
};

fn weldVertices(data: *const WeldData, tolerance: f32) c_int {
    const vertexCount = data.vertexCount;
    var uniqueCount: c_int = 0;
    const stride = data.stride;

    // Create spatial hash and find duplicates
    var spatialHash: SpatialHash = undefined;
    createSpatialHash(&spatialHash, data.srcVertices, vertexCount, stride, tolerance);
    var vertexMapping: c.b3DynamicArray_int = .{};
    array.resize(&vertexMapping, vertexCount);

    var i: c_int = 0;
    while (i < vertexCount) : (i += 1) {
        const duplicateIndex = spatialHashFindDuplicate(&spatialHash, i);

        if (duplicateIndex == c.B3_NULL_INDEX) {
            // New unique vertex
            vertexMapping.data[@intCast(i)] = uniqueCount;
            data.dstVertices[@intCast(uniqueCount)] = getStridedVertex(data.srcVertices, i, stride);
            uniqueCount += 1;
        } else {
            // Found duplicate, map to existing vertex
            vertexMapping.data[@intCast(i)] = vertexMapping.data[@intCast(duplicateIndex)];
        }
    }

    // Update indices to reference the new vertex array
    for (0..@intCast(data.indexCount)) |k| {
        const srcIndex = data.srcIndices[k];
        base.assert(0 <= srcIndex and srcIndex < vertexCount);
        data.dstIndices[k] = vertexMapping.data[@intCast(srcIndex)];
    }

    destroySpatialHash(&spatialHash);
    array.destroy(&vertexMapping);

    return uniqueCount;
}

// ---------------------------------------------------------------------------
// BVH build.

fn storeLeaf(node: *MeshNode, aabb: *const AABB, triangleCount: usize, triangleOffset: c_int) void {
    // asLeaf.type = B3_LEAF_NODE, asLeaf.triangleCount = triangleCount.
    node.data = leaf_node | @as(u32, @truncate(triangleCount)) << 2;
    node.triangleOffset = @bitCast(triangleOffset);
    node.lowerBound = aabb.lowerBound;
    node.upperBound = aabb.upperBound;
}

const Primitive = extern struct {
    aabb: AABB,
    center: Vec3,
    triangleIndex: c_int,
    binIndex: [3]i8,
};

comptime {
    // The primitive floats must be contiguous: lowerBound, upperBound, center.
    std.debug.assert(@offsetOf(Primitive, "aabb") + @offsetOf(AABB, "upperBound") == 3 * @sizeOf(f32));
    std.debug.assert(@offsetOf(Primitive, "center") == 6 * @sizeOf(f32));
}

/// b3LoadW4( &primitive->aabb.lowerBound.x + first ): four of the nine floats.
fn loadPrimitive(primitive: *const Primitive, comptime first: usize) W4 {
    const floats: [*]const f32 = @ptrCast(&primitive.aabb.lowerBound.x);
    return floats[first..][0..4].*;
}

/// b3PrimitiveLanes: three lanes starting at first.
fn primitiveLanes(v: W4, comptime first: usize) Vec3 {
    const lanes: [4]f32 = v;
    return .{ .x = lanes[first], .y = lanes[first + 1], .z = lanes[first + 2] };
}

fn primitiveBounds(primitives: []const Primitive) AABB {
    var lower = splatW4(flt_max);
    var upper = splatW4(-flt_max);

    for (primitives) |*primitive| {
        lower = minW4(lower, loadPrimitive(primitive, 0));
        upper = maxW4(upper, loadPrimitive(primitive, 2));
    }

    return .{ .lowerBound = primitiveLanes(lower, 0), .upperBound = primitiveLanes(upper, 1) };
}

/// Bounds of the centers: lanes 1..3 of the load at float 5.
fn primitiveCenterBounds(primitives: []const Primitive) AABB {
    var lower = loadPrimitive(&primitives[0], 5);
    var upper = lower;

    for (primitives[1..]) |*primitive| {
        const center = loadPrimitive(primitive, 5);
        lower = minW4(lower, center);
        upper = maxW4(upper, center);
    }

    return .{ .lowerBound = primitiveLanes(lower, 1), .upperBound = primitiveLanes(upper, 1) };
}

const Bucket = struct {
    lower: W4,
    upper: W4,
    count: c_int,
};

const Split = struct {
    leftBounds: AABB,
    rightBounds: AABB,
    axis: c_int,
    index: c_int,
};

fn splitBinnedSah(primitives: []Primitive) Split {
    const count: c_int = @intCast(primitives.len);

    // The C leaves the bounds unset when no split is found; the caller then ignores them.
    var split = std.mem.zeroes(Split);
    split.axis = -1;
    split.index = -1;

    // Compute bounds of primitive centroids and choose split axis
    const bounds = primitiveCenterBounds(primitives);
    const emptyLower = splatW4(flt_max);
    const emptyUpper = splatW4(-flt_max);

    // Compute costs for splitting after each bucket and keep track of best split
    // This is a small O(n^2) loop. This can be further optimized, but it is already
    // very fast and is kept for simplicity right now.
    var bestBucket: c_int = -1;
    var bestCost: f32 = flt_max;

    const extent = c.b3AABB_Extents(bounds);
    var binAxis: [3]bool = undefined;
    var factors: [3]f32 = undefined;
    var axisBuckets: [3][bin_count]Bucket = undefined;
    for (0..3) |axis| {
        const a: c_int = @intCast(axis);
        binAxis[axis] = c.b3GetByIndex(extent, a) >= linearSlop();
        factors[axis] = if (binAxis[axis])
            bin_scale / (c.b3GetByIndex(bounds.upperBound, a) - c.b3GetByIndex(bounds.lowerBound, a))
        else
            0.0;

        for (&axisBuckets[axis]) |*bucket| {
            bucket.* = .{ .lower = emptyLower, .upper = emptyUpper, .count = 0 };
        }
    }

    for (primitives) |*primitive| {
        const center = primitive.center;
        const indexX: c_int = @intFromFloat(factors[0] * (center.x - bounds.lowerBound.x));
        const indexY: c_int = @intFromFloat(factors[1] * (center.y - bounds.lowerBound.y));
        const indexZ: c_int = @intFromFloat(factors[2] * (center.z - bounds.lowerBound.z));
        base.assert(0 <= indexX and indexX < bin_count);
        base.assert(0 <= indexY and indexY < bin_count);
        base.assert(0 <= indexZ and indexZ < bin_count);

        primitive.binIndex = .{ @intCast(indexX), @intCast(indexY), @intCast(indexZ) };

        const lower = loadPrimitive(primitive, 0);
        const upper = loadPrimitive(primitive, 2);

        for ([3]c_int{ indexX, indexY, indexZ }, 0..) |index, axis| {
            const bucket = &axisBuckets[axis][@intCast(index)];
            bucket.count += 1;
            bucket.lower = minW4(bucket.lower, lower);
            bucket.upper = maxW4(bucket.upper, upper);
        }
    }

    for (0..3) |axis| {
        if (binAxis[axis] == false) continue;

        const buckets = &axisBuckets[axis];

        // Evaluate splits
        for (0..bin_count - 1) |i| {
            var leftCount: c_int = 0;
            var leftLower = emptyLower;
            var leftUpper = emptyUpper;
            for (buckets[0 .. i + 1]) |*bucket| {
                leftCount += bucket.count;
                leftLower = minW4(leftLower, bucket.lower);
                leftUpper = maxW4(leftUpper, bucket.upper);
            }

            var rightCount: c_int = 0;
            var rightLower = emptyLower;
            var rightUpper = emptyUpper;
            for (buckets[i + 1 ..]) |*bucket| {
                rightCount += bucket.count;
                rightLower = minW4(rightLower, bucket.lower);
                rightUpper = maxW4(rightUpper, bucket.upper);
            }

            const leftBounds = AABB{ .lowerBound = primitiveLanes(leftLower, 0), .upperBound = primitiveLanes(leftUpper, 1) };
            const rightBounds = AABB{ .lowerBound = primitiveLanes(rightLower, 0), .upperBound = primitiveLanes(rightUpper, 1) };

            base.assert(leftCount + rightCount == count);
            if (leftCount > 0 and rightCount > 0) {
                const cost = @as(f32, @floatFromInt(leftCount)) * c.b3AABB_Area(leftBounds) +
                    @as(f32, @floatFromInt(rightCount)) * c.b3AABB_Area(rightBounds);

                if (cost < bestCost) {
                    bestBucket = @intCast(i);
                    bestCost = cost;

                    split.axis = @intCast(axis);
                    split.index = leftCount;
                    split.leftBounds = leftBounds;
                    split.rightBounds = rightBounds;
                }
            }
        }
    }

    // Partition
    if (bestBucket >= 0) {
        const axis: usize = @intCast(split.axis);

        var splitIndex: usize = 0;
        for (0..primitives.len) |i| {
            const index: c_int = primitives[i].binIndex[axis];

            if (index <= bestBucket) {
                std.mem.swap(Primitive, &primitives[i], &primitives[splitIndex]);
                splitIndex += 1;
            }
        }
        base.assert(splitIndex == split.index);
    }

    return split;
}

fn splitHalf(primitives: []Primitive) Split {
    // Split in the middle
    const splitIndex = primitives.len / 2;

    const leftBounds = primitiveBounds(primitives[0..splitIndex]);
    const rightBounds = primitiveBounds(primitives[splitIndex..]);

    const bounds = c.b3AABB_Union(leftBounds, rightBounds);
    const axis = c.b3MajorAxis(c.b3AABB_Extents(bounds));

    return .{
        .axis = axis,
        .index = @intCast(splitIndex),
        .leftBounds = leftBounds,
        .rightBounds = rightBounds,
    };
}

/// Hoare partition of the primitives about pivot on one center coordinate.
/// Returns the index of the first primitive at or above the pivot.
fn partitionCenters(primitives: []Primitive, comptime coordinate: []const u8, pivot: f32) usize {
    var front: usize = 0;
    var back: usize = primitives.len;
    while (front < back) {
        while (front < back and @field(primitives[front].center, coordinate) < pivot) {
            front += 1;
        }

        while (front < back and @field(primitives[back - 1].center, coordinate) >= pivot) {
            back -= 1;
        }

        if (front < back) {
            // Swap primitives
            std.mem.swap(Primitive, &primitives[front], &primitives[back - 1]);

            front += 1;
            back -= 1;
        }
    }
    base.assert(front == back);
    return front;
}

fn splitMedian(primitives: []Primitive) Split {
    const count = primitives.len;
    base.assert(count > 2);

    const centerBounds = primitiveCenterBounds(primitives);
    const lowerBound = centerBounds.lowerBound;
    const upperBound = centerBounds.upperBound;

    const d = c.b3Sub(upperBound, lowerBound);
    const center = c.b3MulSV(0.5, c.b3Add(lowerBound, upperBound));

    var split = std.mem.zeroes(Split);
    split.index = -1;

    // Partition longest axis using the Hoare partition scheme
    // https://en.wikipedia.org/wiki/Quicksort
    // https://nicholasvadivelu.com/2021/01/11/array-partition/
    var splitIndex: usize = undefined;
    if (d.x >= d.y and d.x >= d.z) {
        split.axis = 0;
        splitIndex = partitionCenters(primitives, "x", center.x);
    } else if (d.y >= d.z) {
        split.axis = 1;
        splitIndex = partitionCenters(primitives, "y", center.y);
    } else {
        split.axis = 2;
        splitIndex = partitionCenters(primitives, "z", center.z);
    }
    base.assert(splitIndex < count);

    if (splitIndex == 0 or splitIndex == count - 1) {
        // failed to split
        splitIndex = count / 2;
    }

    split.index = @intCast(splitIndex);
    split.leftBounds = primitiveBounds(primitives[0..splitIndex]);
    split.rightBounds = primitiveBounds(primitives[splitIndex..]);
    return split;
}

/// primitives is the sub-array being built, starting at offset in the full primitive array.
fn buildRecursive(nodes: *NodeArray, primitives: []Primitive, offset: c_int, useMedianSplit: bool, height: *c_int) c_int {
    const count = primitives.len;
    if (count > desired_triangles_per_leaf) {
        // Try to split the input set using the SAH
        var split = if (useMedianSplit) splitMedian(primitives) else splitBinnedSah(primitives);

        if (split.axis < 0) {
            if (count > maximum_triangles_per_leaf) {
                // Re-split. This is a less optimal split and can create more false positives!
                split = splitHalf(primitives);
            } else {
                const bounds = primitiveBounds(primitives);

                // We have only a few triangles left. Create a leaf. (As in the C, height is left unset.)
                const index = array.addIndex(nodes);
                storeLeaf(array.get(nodes, index), &bounds, count, offset);

                return index;
            }
        }

        // Allocate node and recurse
        const index = array.addIndex(nodes);
        var heightLeft: c_int = 0;
        var heightRight: c_int = 0;
        const splitIndex: usize = @intCast(split.index);
        const leftIndex = buildRecursive(nodes, primitives[0..splitIndex], offset, useMedianSplit, &heightLeft);
        const rightIndex = buildRecursive(nodes, primitives[splitIndex..], offset + split.index, useMedianSplit, &heightRight);

        height.* = c.b3MaxInt(heightLeft, heightRight) + 1;

        base.assert(leftIndex - index == 1 and rightIndex - index > 1);

        const aabb = c.b3AABB_Union(split.leftBounds, split.rightBounds);
        const node = array.get(nodes, index);
        // asNode.axis = split.axis, asNode.childOffset = rightIndex - index.
        node.data = @as(u32, @intCast(split.axis)) | @as(u32, @truncate(@as(c_uint, @bitCast(rightIndex - index)))) << 2;
        node.lowerBound = aabb.lowerBound;
        node.upperBound = aabb.upperBound;

        // Zero so mesh->hash is deterministic
        node.triangleOffset = 0;

        return index;
    }

    const aabb = primitiveBounds(primitives);

    const index = array.addIndex(nodes);
    storeLeaf(array.get(nodes, index), &aabb, count, offset);

    height.* = 1;

    return index;
}

/// Sort triangles in depth-first-order. Fails if the BVH is deeper than the stack.
fn sortMeshTriangles(mesh: *MeshData) bool {
    const triangles = blobArray(MeshTriangle, mesh, mesh.triangleOffset).?;
    const materialIndices = blobArray(u8, mesh, mesh.materialOffset).?;
    const triangleTotal: usize = @intCast(mesh.triangleCount);

    var offset: c_int = 0;
    var tempTriangles: DynArray(MeshTriangle) = .{};
    array.createN(&tempTriangles, mesh.triangleCount);

    var tempMaterialIndices: DynArray(u8) = .{};
    array.createN(&tempMaterialIndices, mesh.triangleCount);

    var count: usize = 0;
    var stack: [mesh_stack_size]*MeshNode = undefined;
    stack[count] = &meshNodes(mesh).?[0];
    count += 1;

    while (count > 0) {
        count -= 1;
        const node = stack[count];

        if (node.isLeaf() == false) {
            if (count >= mesh_stack_size - 2) {
                // The C returns here without destroying the temp arrays; so does this.
                return false;
            }

            stack[count] = @constCast(getRightChild(node));
            count += 1;
            stack[count] = @constCast(getLeftChild(node));
            count += 1;
        } else {
            const triangleCount = node.triangleCount();
            const triangleOffset: c_int = @intCast(node.triangleOffset);

            var triangle: c_int = 0;
            while (triangle < triangleCount) : (triangle += 1) {
                const index: usize = @intCast(triangleOffset + triangle);
                array.push(&tempTriangles, triangles[index]);
                array.push(&tempMaterialIndices, materialIndices[index]);
            }

            node.triangleOffset = @intCast(offset);
            offset += triangleCount;
        }
    }

    base.assert(offset == tempTriangles.count);
    base.assert(tempTriangles.count == mesh.triangleCount);
    base.assert(tempMaterialIndices.count == mesh.triangleCount);

    // Copy sorted triangle array back to tree
    @memcpy(triangles[0..triangleTotal], tempTriangles.data[0..triangleTotal]);
    @memcpy(materialIndices[0..triangleTotal], tempMaterialIndices.data[0..triangleTotal]);

    array.destroy(&tempTriangles);
    array.destroy(&tempMaterialIndices);

    return true;
}

// ---------------------------------------------------------------------------
// Edge angles and vertex rings.

const MeshEdge = extern struct {
    vertex1: c_int,
    vertex2: c_int,
    triangle1: c_int,
    triangle2: c_int,
    triangleCount: u16,

    // The index of an edge within the parent triangle: 0, 1, or 2. 0xFF is unset
    triangleEdgeIndex1: u8,
    triangleEdgeIndex2: u8,
};

/// Lookup table for 8-bit compressed triangle neighbor angles.
const quantized_cos_sin = [255]c.b3CosSin{
    .{ .cosine = 1.0, .sine = 0.0 },
    .{ .cosine = 0.9999235, .sine = 0.012368159 },
    .{ .cosine = 0.99969405, .sine = 0.024734428 },
    .{ .cosine = 0.9993117, .sine = 0.03709691 },
    .{ .cosine = 0.99877644, .sine = 0.04945372 },
    .{ .cosine = 0.99808836, .sine = 0.061802965 },
    .{ .cosine = 0.99724764, .sine = 0.074142754 },
    .{ .cosine = 0.9962543, .sine = 0.0864712 },
    .{ .cosine = 0.99510866, .sine = 0.09878642 },
    .{ .cosine = 0.9938107, .sine = 0.111086525 },
    .{ .cosine = 0.9923608, .sine = 0.12336964 },
    .{ .cosine = 0.990759, .sine = 0.13563387 },
    .{ .cosine = 0.9890057, .sine = 0.14787737 },
    .{ .cosine = 0.9871011, .sine = 0.16009824 },
    .{ .cosine = 0.9850455, .sine = 0.17229462 },
    .{ .cosine = 0.98283917, .sine = 0.18446463 },
    .{ .cosine = 0.98048246, .sine = 0.19660644 },
    .{ .cosine = 0.97797585, .sine = 0.20871817 },
    .{ .cosine = 0.97531956, .sine = 0.22079796 },
    .{ .cosine = 0.9725141, .sine = 0.23284398 },
    .{ .cosine = 0.96955985, .sine = 0.24485438 },
    .{ .cosine = 0.9664573, .sine = 0.25682732 },
    .{ .cosine = 0.9632069, .sine = 0.26876098 },
    .{ .cosine = 0.9598091, .sine = 0.2806535 },
    .{ .cosine = 0.95626456, .sine = 0.29250312 },
    .{ .cosine = 0.9525737, .sine = 0.304308 },
    .{ .cosine = 0.9487371, .sine = 0.3160663 },
    .{ .cosine = 0.9447554, .sine = 0.32777625 },
    .{ .cosine = 0.9406291, .sine = 0.33943605 },
    .{ .cosine = 0.936359, .sine = 0.35104394 },
    .{ .cosine = 0.9319456, .sine = 0.36259815 },
    .{ .cosine = 0.9273896, .sine = 0.37409684 },
    .{ .cosine = 0.9226918, .sine = 0.38553834 },
    .{ .cosine = 0.9178528, .sine = 0.39692086 },
    .{ .cosine = 0.91287345, .sine = 0.40824264 },
    .{ .cosine = 0.9077544, .sine = 0.419502 },
    .{ .cosine = 0.9024965, .sine = 0.43069714 },
    .{ .cosine = 0.89710057, .sine = 0.44182643 },
    .{ .cosine = 0.89156735, .sine = 0.4528881 },
    .{ .cosine = 0.88589776, .sine = 0.4638805 },
    .{ .cosine = 0.8800927, .sine = 0.47480196 },
    .{ .cosine = 0.8741529, .sine = 0.48565078 },
    .{ .cosine = 0.8680794, .sine = 0.4964253 },
    .{ .cosine = 0.8618732, .sine = 0.5071239 },
    .{ .cosine = 0.8555351, .sine = 0.51774484 },
    .{ .cosine = 0.8490661, .sine = 0.52828664 },
    .{ .cosine = 0.8424672, .sine = 0.5387476 },
    .{ .cosine = 0.83573943, .sine = 0.5491262 },
    .{ .cosine = 0.8288838, .sine = 0.55942076 },
    .{ .cosine = 0.82190144, .sine = 0.5696297 },
    .{ .cosine = 0.8147933, .sine = 0.57975155 },
    .{ .cosine = 0.8075605, .sine = 0.58978474 },
    .{ .cosine = 0.8002042, .sine = 0.59972763 },
    .{ .cosine = 0.79272544, .sine = 0.60957885 },
    .{ .cosine = 0.78512543, .sine = 0.6193367 },
    .{ .cosine = 0.7774054, .sine = 0.62899995 },
    .{ .cosine = 0.7695663, .sine = 0.6385669 },
    .{ .cosine = 0.76160955, .sine = 0.6480362 },
    .{ .cosine = 0.7535363, .sine = 0.65740633 },
    .{ .cosine = 0.74534774, .sine = 0.66667587 },
    .{ .cosine = 0.73704517, .sine = 0.6758435 },
    .{ .cosine = 0.7286299, .sine = 0.6849077 },
    .{ .cosine = 0.7201031, .sine = 0.6938671 },
    .{ .cosine = 0.71146613, .sine = 0.70272034 },
    .{ .cosine = 0.70272034, .sine = 0.71146613 },
    .{ .cosine = 0.6938671, .sine = 0.7201031 },
    .{ .cosine = 0.6849077, .sine = 0.7286299 },
    .{ .cosine = 0.6758435, .sine = 0.73704517 },
    .{ .cosine = 0.66667587, .sine = 0.74534774 },
    .{ .cosine = 0.65740633, .sine = 0.7535363 },
    .{ .cosine = 0.6480362, .sine = 0.76160955 },
    .{ .cosine = 0.6385669, .sine = 0.7695663 },
    .{ .cosine = 0.62899995, .sine = 0.7774054 },
    .{ .cosine = 0.6193367, .sine = 0.78512543 },
    .{ .cosine = 0.60957885, .sine = 0.79272544 },
    .{ .cosine = 0.59972763, .sine = 0.8002042 },
    .{ .cosine = 0.58978474, .sine = 0.8075605 },
    .{ .cosine = 0.57975155, .sine = 0.8147933 },
    .{ .cosine = 0.5696297, .sine = 0.82190144 },
    .{ .cosine = 0.55942076, .sine = 0.8288838 },
    .{ .cosine = 0.5491262, .sine = 0.83573943 },
    .{ .cosine = 0.5387476, .sine = 0.8424672 },
    .{ .cosine = 0.52828664, .sine = 0.8490661 },
    .{ .cosine = 0.51774484, .sine = 0.8555351 },
    .{ .cosine = 0.5071239, .sine = 0.8618732 },
    .{ .cosine = 0.4964253, .sine = 0.8680794 },
    .{ .cosine = 0.48565078, .sine = 0.8741529 },
    .{ .cosine = 0.47480196, .sine = 0.8800927 },
    .{ .cosine = 0.4638805, .sine = 0.88589776 },
    .{ .cosine = 0.4528881, .sine = 0.89156735 },
    .{ .cosine = 0.44182643, .sine = 0.89710057 },
    .{ .cosine = 0.43069714, .sine = 0.9024965 },
    .{ .cosine = 0.419502, .sine = 0.9077544 },
    .{ .cosine = 0.40824264, .sine = 0.91287345 },
    .{ .cosine = 0.39692086, .sine = 0.9178528 },
    .{ .cosine = 0.38553834, .sine = 0.9226918 },
    .{ .cosine = 0.37409684, .sine = 0.9273896 },
    .{ .cosine = 0.36259815, .sine = 0.9319456 },
    .{ .cosine = 0.35104394, .sine = 0.936359 },
    .{ .cosine = 0.33943605, .sine = 0.9406291 },
    .{ .cosine = 0.32777625, .sine = 0.9447554 },
    .{ .cosine = 0.3160663, .sine = 0.9487371 },
    .{ .cosine = 0.304308, .sine = 0.9525737 },
    .{ .cosine = 0.29250312, .sine = 0.95626456 },
    .{ .cosine = 0.2806535, .sine = 0.9598091 },
    .{ .cosine = 0.26876098, .sine = 0.9632069 },
    .{ .cosine = 0.25682732, .sine = 0.9664573 },
    .{ .cosine = 0.24485438, .sine = 0.96955985 },
    .{ .cosine = 0.23284398, .sine = 0.9725141 },
    .{ .cosine = 0.22079796, .sine = 0.97531956 },
    .{ .cosine = 0.20871817, .sine = 0.97797585 },
    .{ .cosine = 0.19660644, .sine = 0.98048246 },
    .{ .cosine = 0.18446463, .sine = 0.98283917 },
    .{ .cosine = 0.17229462, .sine = 0.9850455 },
    .{ .cosine = 0.16009824, .sine = 0.9871011 },
    .{ .cosine = 0.14787737, .sine = 0.9890057 },
    .{ .cosine = 0.13563387, .sine = 0.990759 },
    .{ .cosine = 0.12336964, .sine = 0.9923608 },
    .{ .cosine = 0.111086525, .sine = 0.9938107 },
    .{ .cosine = 0.09878642, .sine = 0.99510866 },
    .{ .cosine = 0.0864712, .sine = 0.9962543 },
    .{ .cosine = 0.074142754, .sine = 0.99724764 },
    .{ .cosine = 0.061802965, .sine = 0.99808836 },
    .{ .cosine = 0.04945372, .sine = 0.99877644 },
    .{ .cosine = 0.03709691, .sine = 0.9993117 },
    .{ .cosine = 0.024734428, .sine = 0.99969405 },
    .{ .cosine = 0.012368159, .sine = 0.9999235 },
    .{ .cosine = 0.0, .sine = 1.0 },
    .{ .cosine = -0.012368159, .sine = 0.9999235 },
    .{ .cosine = -0.024734428, .sine = 0.99969405 },
    .{ .cosine = -0.03709691, .sine = 0.9993117 },
    .{ .cosine = -0.04945372, .sine = 0.99877644 },
    .{ .cosine = -0.061802965, .sine = 0.99808836 },
    .{ .cosine = -0.074142754, .sine = 0.99724764 },
    .{ .cosine = -0.0864712, .sine = 0.9962543 },
    .{ .cosine = -0.09878642, .sine = 0.99510866 },
    .{ .cosine = -0.111086525, .sine = 0.9938107 },
    .{ .cosine = -0.12336964, .sine = 0.9923608 },
    .{ .cosine = -0.13563387, .sine = 0.990759 },
    .{ .cosine = -0.14787737, .sine = 0.9890057 },
    .{ .cosine = -0.16009824, .sine = 0.9871011 },
    .{ .cosine = -0.17229462, .sine = 0.9850455 },
    .{ .cosine = -0.18446463, .sine = 0.98283917 },
    .{ .cosine = -0.19660644, .sine = 0.98048246 },
    .{ .cosine = -0.20871817, .sine = 0.97797585 },
    .{ .cosine = -0.22079796, .sine = 0.97531956 },
    .{ .cosine = -0.23284398, .sine = 0.9725141 },
    .{ .cosine = -0.24485438, .sine = 0.96955985 },
    .{ .cosine = -0.25682732, .sine = 0.9664573 },
    .{ .cosine = -0.26876098, .sine = 0.9632069 },
    .{ .cosine = -0.2806535, .sine = 0.9598091 },
    .{ .cosine = -0.29250312, .sine = 0.95626456 },
    .{ .cosine = -0.304308, .sine = 0.9525737 },
    .{ .cosine = -0.3160663, .sine = 0.9487371 },
    .{ .cosine = -0.32777625, .sine = 0.9447554 },
    .{ .cosine = -0.33943605, .sine = 0.9406291 },
    .{ .cosine = -0.35104394, .sine = 0.936359 },
    .{ .cosine = -0.36259815, .sine = 0.9319456 },
    .{ .cosine = -0.37409684, .sine = 0.9273896 },
    .{ .cosine = -0.38553834, .sine = 0.9226918 },
    .{ .cosine = -0.39692086, .sine = 0.9178528 },
    .{ .cosine = -0.40824264, .sine = 0.91287345 },
    .{ .cosine = -0.419502, .sine = 0.9077544 },
    .{ .cosine = -0.43069714, .sine = 0.9024965 },
    .{ .cosine = -0.44182643, .sine = 0.89710057 },
    .{ .cosine = -0.4528881, .sine = 0.89156735 },
    .{ .cosine = -0.4638805, .sine = 0.88589776 },
    .{ .cosine = -0.47480196, .sine = 0.8800927 },
    .{ .cosine = -0.48565078, .sine = 0.8741529 },
    .{ .cosine = -0.4964253, .sine = 0.8680794 },
    .{ .cosine = -0.5071239, .sine = 0.8618732 },
    .{ .cosine = -0.51774484, .sine = 0.8555351 },
    .{ .cosine = -0.52828664, .sine = 0.8490661 },
    .{ .cosine = -0.5387476, .sine = 0.8424672 },
    .{ .cosine = -0.5491262, .sine = 0.83573943 },
    .{ .cosine = -0.55942076, .sine = 0.8288838 },
    .{ .cosine = -0.5696297, .sine = 0.82190144 },
    .{ .cosine = -0.57975155, .sine = 0.8147933 },
    .{ .cosine = -0.58978474, .sine = 0.8075605 },
    .{ .cosine = -0.59972763, .sine = 0.8002042 },
    .{ .cosine = -0.60957885, .sine = 0.79272544 },
    .{ .cosine = -0.6193367, .sine = 0.78512543 },
    .{ .cosine = -0.62899995, .sine = 0.7774054 },
    .{ .cosine = -0.6385669, .sine = 0.7695663 },
    .{ .cosine = -0.6480362, .sine = 0.76160955 },
    .{ .cosine = -0.65740633, .sine = 0.7535363 },
    .{ .cosine = -0.66667587, .sine = 0.74534774 },
    .{ .cosine = -0.6758435, .sine = 0.73704517 },
    .{ .cosine = -0.6849077, .sine = 0.7286299 },
    .{ .cosine = -0.6938671, .sine = 0.7201031 },
    .{ .cosine = -0.70272034, .sine = 0.71146613 },
    .{ .cosine = -0.71146613, .sine = 0.70272034 },
    .{ .cosine = -0.7201031, .sine = 0.6938671 },
    .{ .cosine = -0.7286299, .sine = 0.6849077 },
    .{ .cosine = -0.73704517, .sine = 0.6758435 },
    .{ .cosine = -0.74534774, .sine = 0.66667587 },
    .{ .cosine = -0.7535363, .sine = 0.65740633 },
    .{ .cosine = -0.76160955, .sine = 0.6480362 },
    .{ .cosine = -0.7695663, .sine = 0.6385669 },
    .{ .cosine = -0.7774054, .sine = 0.62899995 },
    .{ .cosine = -0.78512543, .sine = 0.6193367 },
    .{ .cosine = -0.79272544, .sine = 0.60957885 },
    .{ .cosine = -0.8002042, .sine = 0.59972763 },
    .{ .cosine = -0.8075605, .sine = 0.58978474 },
    .{ .cosine = -0.8147933, .sine = 0.57975155 },
    .{ .cosine = -0.82190144, .sine = 0.5696297 },
    .{ .cosine = -0.8288838, .sine = 0.55942076 },
    .{ .cosine = -0.83573943, .sine = 0.5491262 },
    .{ .cosine = -0.8424672, .sine = 0.5387476 },
    .{ .cosine = -0.8490661, .sine = 0.52828664 },
    .{ .cosine = -0.8555351, .sine = 0.51774484 },
    .{ .cosine = -0.8618732, .sine = 0.5071239 },
    .{ .cosine = -0.8680794, .sine = 0.4964253 },
    .{ .cosine = -0.8741529, .sine = 0.48565078 },
    .{ .cosine = -0.8800927, .sine = 0.47480196 },
    .{ .cosine = -0.88589776, .sine = 0.4638805 },
    .{ .cosine = -0.89156735, .sine = 0.4528881 },
    .{ .cosine = -0.89710057, .sine = 0.44182643 },
    .{ .cosine = -0.9024965, .sine = 0.43069714 },
    .{ .cosine = -0.9077544, .sine = 0.419502 },
    .{ .cosine = -0.91287345, .sine = 0.40824264 },
    .{ .cosine = -0.9178528, .sine = 0.39692086 },
    .{ .cosine = -0.9226918, .sine = 0.38553834 },
    .{ .cosine = -0.9273896, .sine = 0.37409684 },
    .{ .cosine = -0.9319456, .sine = 0.36259815 },
    .{ .cosine = -0.936359, .sine = 0.35104394 },
    .{ .cosine = -0.9406291, .sine = 0.33943605 },
    .{ .cosine = -0.9447554, .sine = 0.32777625 },
    .{ .cosine = -0.9487371, .sine = 0.3160663 },
    .{ .cosine = -0.9525737, .sine = 0.304308 },
    .{ .cosine = -0.95626456, .sine = 0.29250312 },
    .{ .cosine = -0.9598091, .sine = 0.2806535 },
    .{ .cosine = -0.9632069, .sine = 0.26876098 },
    .{ .cosine = -0.9664573, .sine = 0.25682732 },
    .{ .cosine = -0.96955985, .sine = 0.24485438 },
    .{ .cosine = -0.9725141, .sine = 0.23284398 },
    .{ .cosine = -0.97531956, .sine = 0.22079796 },
    .{ .cosine = -0.97797585, .sine = 0.20871817 },
    .{ .cosine = -0.98048246, .sine = 0.19660644 },
    .{ .cosine = -0.98283917, .sine = 0.18446463 },
    .{ .cosine = -0.9850455, .sine = 0.17229462 },
    .{ .cosine = -0.9871011, .sine = 0.16009824 },
    .{ .cosine = -0.9890057, .sine = 0.14787737 },
    .{ .cosine = -0.990759, .sine = 0.13563387 },
    .{ .cosine = -0.9923608, .sine = 0.12336964 },
    .{ .cosine = -0.9938107, .sine = 0.111086525 },
    .{ .cosine = -0.99510866, .sine = 0.09878642 },
    .{ .cosine = -0.9962543, .sine = 0.0864712 },
    .{ .cosine = -0.99724764, .sine = 0.074142754 },
    .{ .cosine = -0.99808836, .sine = 0.061802965 },
    .{ .cosine = -0.99877644, .sine = 0.04945372 },
    .{ .cosine = -0.9993117, .sine = 0.03709691 },
    .{ .cosine = -0.99969405, .sine = 0.024734428 },
    .{ .cosine = -0.9999235, .sine = 0.012368159 },
    .{ .cosine = -1.0, .sine = 0.0 },
};

fn getQuantizedCosSin(code: c_int) c.b3CosSin {
    base.assert(-254 <= code and code <= 254);
    const index = c.b3MinInt(if (code < 0) -code else code, 254);
    var cs = quantized_cos_sin[@intCast(index)];
    if (code < 0) {
        cs.sine = -cs.sine;
    }

    return cs;
}

pub export fn b3QuantizeEdgeAngle(radians: f32) i8 {
    const scaled = radians * (edge_angle_steps / c.B3_PI);
    const quantized: c_int = if (scaled >= 0.0) @intFromFloat(scaled + 0.5) else -@as(c_int, @intFromFloat(0.5 - scaled));
    return @intCast(c.b3ClampInt(quantized, -127, 127));
}

// A vertex ring in the blob is a b3VertexRing { uint16_t cliffCount } (the number
// of boundary edges with 90 degree cliffs) followed by b3VertexRingEntry
// { uint16_t code } octahedral encoded mesh-space edge directions.
const VertexRing = u16;
const VertexRingEntry = u16;

fn foldOctahedral(x: f32, y: f32) Vec3 {
    return .{
        .x = (1.0 - c.b3AbsFloat(y)) * @as(f32, if (x >= 0.0) 1.0 else -1.0),
        .y = (1.0 - c.b3AbsFloat(x)) * @as(f32, if (y >= 0.0) 1.0 else -1.0),
        .z = 0.0,
    };
}

fn decodeRingDirection(code: u16) Vec3 {
    var x = @as(f32, @floatFromInt(code & 0xFF)) * (@as(f32, 2.0) / 255.0) - 1.0;
    var y = @as(f32, @floatFromInt(code >> 8)) * (@as(f32, 2.0) / 255.0) - 1.0;
    const z = 1.0 - c.b3AbsFloat(x) - c.b3AbsFloat(y);
    if (z < 0.0) {
        const folded = foldOctahedral(x, y);
        x = folded.x;
        y = folded.y;
    }

    return c.b3Normalize(.{ .x = x, .y = y, .z = z });
}

/// Ring directions as structure of arrays (padded to a multiple of 4 for the
/// wide encode) and their codes.
const RingEncoder = struct {
    x: []f32,
    y: []f32,
    z: []f32,
    entries: []VertexRingEntry,
    count: usize,
};

fn pushRingEntry(encoder: *RingEncoder, direction: Vec3) void {
    const index = encoder.count;
    base.assert(index < encoder.x.len);
    encoder.x[index] = direction.x;
    encoder.y[index] = direction.y;
    encoder.z[index] = direction.z;
    encoder.count = index + 1;
}

fn encodeRingEntries(encoder: *RingEncoder) void {
    const xs = encoder.x;
    const ys = encoder.y;
    const zs = encoder.z;
    const count = encoder.count;

    const paddedCount = (count + 3) & ~@as(usize, 3);
    base.assert(paddedCount <= xs.len);
    for (count..paddedCount) |i| {
        xs[i] = 0.0;
        ys[i] = 0.0;
        zs[i] = 1.0;
    }

    var i: usize = 0;
    while (i < count) : (i += 4) {
        const x: W4 = xs[i..][0..4].*;
        const y: W4 = ys[i..][0..4].*;
        const z: W4 = zs[i..][0..4].*;
        const zero: W4 = @splat(0.0);
        const one = splatW4(1.0);
        const minusOne = splatW4(-1.0);
        const sum = @abs(x) + @abs(y) + @abs(z);
        var ox = x / sum;
        var oy = y / sum;
        const fx = (one - @abs(oy)) * @select(f32, ox < zero, minusOne, one);
        const fy = (one - @abs(ox)) * @select(f32, oy < zero, minusOne, one);
        const below = z < zero;
        ox = @select(f32, below, fx, ox);
        oy = @select(f32, below, fy, oy);
        const scale = splatW4(127.5);
        const half = splatW4(0.5);
        xs[i..][0..4].* = scale * (ox + one) + half;
        ys[i..][0..4].* = scale * (oy + one) + half;
    }

    for (0..count) |k| {
        const u = c.b3ClampInt(@intFromFloat(xs[k]), 0, 255);
        const v = c.b3ClampInt(@intFromFloat(ys[k]), 0, 255);
        encoder.entries[k] = @intCast(u | (v << 8));
    }
}

pub export fn b3GetMeshNeighborNormal(mesh: *const c.b3Mesh, triangleIndex: c_int, edgeIndexIn: c_int, normal: *Vec3) bool {
    const data = mesh.data;
    base.assert(0 <= triangleIndex and triangleIndex < data.*.triangleCount);
    base.assert(0 <= edgeIndexIn and edgeIndexIn < 3);

    const edgeAngles = c.b3GetMeshEdgeAngles(data);
    if (edgeAngles == null) return false;

    var edgeIndex = edgeIndexIn;
    const scale = mesh.scale;
    if (scale.x * scale.y * scale.z < 0.0) {
        // Reflected mesh.
        edgeIndex = 2 - edgeIndex;
    }

    const quantized = edgeAngles[@intCast(3 * triangleIndex + edgeIndex)];
    if (quantized == c.B3_BOUNDARY_EDGE_ANGLE) return false;

    const triangles = c.b3GetMeshTriangles(data);
    const vertices = c.b3GetMeshVertices(data);
    const triangle = triangles[@intCast(triangleIndex)];
    const indices = [3]c_int{ triangle.index1, triangle.index2, triangle.index3 };

    const e: usize = @intCast(edgeIndex);
    const a = vertices[@intCast(indices[e])];
    const b = vertices[@intCast(indices[(e + 1) % 3])];
    const cv = vertices[@intCast(indices[(e + 2) % 3])];
    const n = c.b3Normalize(c.b3Cross(c.b3Sub(b, a), c.b3Sub(cv, a)));
    const outward = c.b3Cross(c.b3Normalize(c.b3Sub(b, a)), n);

    const cs = getQuantizedCosSin(2 * @as(c_int, quantized));
    const unscaled = c.b3Add(c.b3MulSV(cs.cosine, n), c.b3MulSV(cs.sine, outward));

    const absScale = c.b3Abs(scale);
    if (absScale.y == absScale.x and absScale.z == absScale.x) {
        // Shortcut for uniform scale. Common case.
        normal.* = .{
            .x = if (scale.x < 0.0) -unscaled.x else unscaled.x,
            .y = if (scale.y < 0.0) -unscaled.y else unscaled.y,
            .z = if (scale.z < 0.0) -unscaled.z else unscaled.z,
        };
        return true;
    }

    // Handle non-uniform scale.
    const invScale = Vec3{ .x = 1.0 / scale.x, .y = 1.0 / scale.y, .z = 1.0 / scale.z };
    normal.* = c.b3Normalize(c.b3Mul(invScale, unscaled));
    return true;
}

fn getMeshVertexIndex(mesh: *const c.b3Mesh, triangle: MeshTriangle, vertexIndexIn: c_int) c_int {
    var vertexIndex = vertexIndexIn;
    const scale = mesh.scale;
    if (scale.x * scale.y * scale.z < 0.0) {
        // Handle reflection.
        vertexIndex = @rem(3 - vertexIndex, 3);
    }

    const indices = [3]c_int{ triangle.index1, triangle.index2, triangle.index3 };
    return indices[@intCast(vertexIndex)];
}

pub export fn b3GetMeshVertexFlag(mesh: *const c.b3Mesh, triangleIndex: c_int, vertexIndex: c_int) c_int {
    const data = mesh.data;
    base.assert(0 <= triangleIndex and triangleIndex < data.*.triangleCount);
    base.assert(0 <= vertexIndex and vertexIndex < 3);

    const vertexFlags = c.b3GetMeshVertexFlags(data);
    if (vertexFlags == null) return c.b3_flatVertex;

    const triangle = c.b3GetMeshTriangles(data)[@intCast(triangleIndex)];
    const index = getMeshVertexIndex(mesh, triangle, vertexIndex);
    return vertexFlags[@intCast(index)];
}

/// Is the candidate manifold normal in vertex Voronoi region?
pub export fn b3IsInMeshVertexRing(mesh: *const c.b3Mesh, triangleIndex: c_int, vertexIndex: c_int, normal: Vec3, tolerance: f32) bool {
    const data: *const MeshData = mesh.data;
    base.assert(0 <= triangleIndex and triangleIndex < data.triangleCount);
    base.assert(0 <= vertexIndex and vertexIndex < 3);

    if (data.vertexRingOffset == 0) return true;

    const triangles = c.b3GetMeshTriangles(data);
    const triangle = triangles[@intCast(triangleIndex)];
    const vertex: usize = @intCast(getMeshVertexIndex(mesh, triangle, vertexIndex));

    // Account for the mesh scale, including reflection. The cliff scale is separate
    // to maintain the 90 degree angle that all cliffs use.
    const scale = mesh.scale;
    var edgeScale: Vec3 = undefined;
    var cliffScale: Vec3 = undefined;
    const absScale = c.b3Abs(scale);
    const uniform = absScale.y == absScale.x and absScale.z == absScale.x;
    if (uniform) {
        edgeScale = .{
            .x = if (scale.x < 0.0) -1.0 else 1.0,
            .y = if (scale.y < 0.0) -1.0 else 1.0,
            .z = if (scale.z < 0.0) -1.0 else 1.0,
        };
        cliffScale = edgeScale;
    } else {
        edgeScale = scale;
        cliffScale = .{ .x = 1.0 / scale.x, .y = 1.0 / scale.y, .z = 1.0 / scale.z };
    }

    const starts: [*]const c_int = @ptrFromInt(@intFromPtr(data) + @as(usize, @intCast(data.vertexRingOffset)));
    const byteCount = starts[vertex + 1] - starts[vertex];
    if (byteCount == 0) {
        // Flat vertex
        const vertices = c.b3GetMeshVertices(data);
        var faceNormal = c.b3MakeNormalFromPoints(vertices[@intCast(triangle.index1)], vertices[@intCast(triangle.index2)], vertices[@intCast(triangle.index3)]);
        faceNormal = c.b3Normalize(c.b3Mul(cliffScale, faceNormal));
        const cosAngle = c.b3Dot(normal, faceNormal);
        return cosAngle > 0.0 and cosAngle * cosAngle >= 1.0 - tolerance * tolerance;
    }

    const ring: [*]const VertexRing = @ptrFromInt(@intFromPtr(data) + @as(usize, @intCast(starts[vertex])));
    const cliffCount: c_int = ring[0];
    const entries: [*]const VertexRingEntry = ring + 1;
    const entryCount = @divTrunc(byteCount - @as(c_int, @sizeOf(VertexRing)), @as(c_int, @sizeOf(VertexRingEntry)));
    const edgeCount = entryCount - cliffCount;

    const edgeNormal = c.b3Mul(edgeScale, normal);
    const cliffNormal = c.b3Mul(cliffScale, normal);

    var i: c_int = 0;
    while (i < entryCount) : (i += 1) {
        const isCliff = i >= edgeCount;
        const direction = decodeRingDirection(entries[@intCast(i)]);
        const lean = c.b3Dot(if (isCliff) cliffNormal else edgeNormal, direction);

        var limit = tolerance;
        if (uniform == false) {
            limit *= c.b3Length(c.b3Mul(if (isCliff) cliffScale else edgeScale, direction));
        }

        if (lean > limit) return false;
    }

    return true;
}

fn identifyMeshEdges(mesh: *MeshData, normals: []Vec3) void {
    const triangles = blobArray(MeshTriangle, mesh, mesh.triangleOffset).?;
    const vertices = c.b3GetMeshVertices(mesh);
    const flags = blobArray(u8, mesh, mesh.flagsOffset).?;
    const edgeAngles = blobArray(i8, mesh, mesh.edgeAngleOffset).?;

    const triangleCount = mesh.triangleCount;
    const edgeCount = 3 * triangleCount;

    @memset(edgeAngles[0..@intCast(edgeCount)], c.B3_BOUNDARY_EDGE_ANGLE);

    const edges = alloc(MeshEdge, edgeCount);

    for (0..@intCast(triangleCount)) |i| {
        const triangle = &triangles[i];
        const index1 = triangle.index1;
        const index2 = triangle.index2;
        const index3 = triangle.index3;
        const t: c_int = @intCast(i);

        edges[3 * i + 0] = .{
            .vertex1 = c.b3MinInt(index1, index2),
            .vertex2 = c.b3MaxInt(index1, index2),
            .triangle1 = t,
            .triangle2 = c.B3_NULL_INDEX,
            .triangleEdgeIndex1 = 0,
            .triangleEdgeIndex2 = 0xFF,
            .triangleCount = 1,
        };
        edges[3 * i + 1] = .{
            .vertex1 = c.b3MinInt(index2, index3),
            .vertex2 = c.b3MaxInt(index2, index3),
            .triangle1 = t,
            .triangle2 = c.B3_NULL_INDEX,
            .triangleEdgeIndex1 = 1,
            .triangleEdgeIndex2 = 0xFF,
            .triangleCount = 1,
        };
        edges[3 * i + 2] = .{
            .vertex1 = c.b3MinInt(index3, index1),
            .vertex2 = c.b3MaxInt(index3, index1),
            .triangle1 = t,
            .triangle2 = c.B3_NULL_INDEX,
            .triangleEdgeIndex1 = 2,
            .triangleEdgeIndex2 = 0xFF,
            .triangleCount = 1,
        };

        const v1 = vertices[@intCast(index1)];
        const v2 = vertices[@intCast(index2)];
        const v3 = vertices[@intCast(index3)];

        const e1 = c.b3Sub(v2, v1);
        const e2 = c.b3Sub(v3, v1);
        const n = c.b3Cross(e1, e2);

        normals[i] = c.b3Normalize(n);
    }

    // Counting sort for edges. Faster than a hashtable.
    const vertexCount = mesh.vertexCount;
    const edgeStarts = alloc(c_int, vertexCount + 1);
    const sortedEdges = alloc(c_int, edgeCount);
    const stamps = alloc(c_int, vertexCount);
    const firstEdges = alloc(c_int, vertexCount);

    @memset(edgeStarts, 0);
    @memset(stamps, c.B3_NULL_INDEX);

    for (edges) |*edge| {
        base.assert(0 <= edge.vertex1 and edge.vertex2 < vertexCount);
        edgeStarts[@intCast(edge.vertex1 + 1)] += 1;
    }

    for (0..@intCast(vertexCount)) |i| {
        edgeStarts[i + 1] += edgeStarts[i];
    }

    for (edges, 0..) |*edge, i| {
        const vertex1: usize = @intCast(edge.vertex1);
        sortedEdges[@intCast(edgeStarts[vertex1])] = @intCast(i);
        edgeStarts[vertex1] += 1;
    }

    // Find unique edges and assign adjacency
    var begin: usize = 0;
    for (0..@intCast(vertexCount)) |vertex1| {
        const end: usize = @intCast(edgeStarts[vertex1]);
        for (sortedEdges[begin..end]) |i| {
            const edge = &edges[@intCast(i)];
            const vertex2: usize = @intCast(edge.vertex2);

            // Establish twin.
            if (stamps[vertex2] != vertex1) {
                stamps[vertex2] = @intCast(vertex1);
                firstEdges[vertex2] = i;
                continue;
            }

            const otherIndex = firstEdges[vertex2];
            base.assert(otherIndex < i);

            const first = &edges[@intCast(otherIndex)];
            if (first.triangleCount == 1) {
                first.triangle2 = edge.triangle1;
                first.triangleEdgeIndex2 = edge.triangleEdgeIndex1;
            }

            first.triangleCount += 1;
        }

        begin = end;
    }

    free(firstEdges);
    free(stamps);
    free(sortedEdges);
    free(edgeStarts);

    const angleCapacity = (@divTrunc(edgeCount, 2) + 3) & ~@as(c_int, 3);
    const angleYs = alloc(f32, angleCapacity);
    const angleXs = alloc(f32, angleCapacity);
    const angleLengthSqs = alloc(f32, angleCapacity);
    const angleSlots = alloc(c_int, 2 * angleCapacity);
    var angleCount: usize = 0;

    for (edges) |*edge| {
        if (edge.triangleCount != 2) continue;

        base.assert(edge.triangleEdgeIndex1 < 3);
        base.assert(edge.triangleEdgeIndex2 < 3);

        const triangle1 = &triangles[@intCast(edge.triangle1)];
        const triangle2 = &triangles[@intCast(edge.triangle2)];
        const flag1 = &flags[@intCast(edge.triangle1)];
        const flag2 = &flags[@intCast(edge.triangle2)];

        const j1 = triangle2.index1;
        const j2 = triangle2.index2;
        const j3 = triangle2.index3;

        var opposite: c_int = c.B3_NULL_INDEX;

        switch (edge.triangleEdgeIndex2) {
            0 => opposite = j3,
            1 => opposite = j1,
            2 => opposite = j2,
            else => base.assert(false),
        }

        const m1 = triangle1.index1;
        const m2 = triangle1.index2;
        const m3 = triangle1.index3;

        const v1 = vertices[@intCast(m1)];
        const v2 = vertices[@intCast(m2)];
        const v3 = vertices[@intCast(m3)];
        const p = vertices[@intCast(opposite)];
        const n1 = normals[@intCast(edge.triangle1)];
        const n2 = normals[@intCast(edge.triangle2)];

        // Quantize the angles between neighboring normals.
        const indices1 = [3]c_int{ m1, m2, m3 };
        const indices2 = [3]c_int{ j1, j2, j3 };
        const k1: usize = edge.triangleEdgeIndex1;
        const k2: usize = edge.triangleEdgeIndex2;
        if (indices1[k1] == indices2[(k2 + 1) % 3]) {
            const a = vertices[@intCast(indices1[k1])];
            const b = vertices[@intCast(indices1[(k1 + 1) % 3])];
            const edgeVector = c.b3Sub(b, a);
            const outward = c.b3Cross(edgeVector, n1);
            base.assert(angleCount < angleYs.len);
            angleYs[angleCount] = c.b3Dot(n2, outward);
            angleXs[angleCount] = c.b3Dot(n2, n1);
            angleLengthSqs[angleCount] = c.b3Dot(edgeVector, edgeVector);
            angleSlots[2 * angleCount + 0] = 3 * edge.triangle1 + @as(c_int, @intCast(k1));
            angleSlots[2 * angleCount + 1] = 3 * edge.triangle2 + @as(c_int, @intCast(k2));
            angleCount += 1;
        }

        const cos5Deg: f32 = 0.9962;
        const signedVolume = c.b3SignedVolume(v1, v2, v3, p);
        const cosAngle = c.b3Dot(n1, n2);
        if (signedVolume > 0.0 or cosAngle > cos5Deg) {
            const edgeFlags = [3]u8{ c.b3_concaveEdge1, c.b3_concaveEdge2, c.b3_concaveEdge3 };
            flag1.* |= edgeFlags[edge.triangleEdgeIndex1];
            flag2.* |= edgeFlags[edge.triangleEdgeIndex2];
        }

        if (signedVolume < 0.0 or cosAngle > cos5Deg) {
            const edgeFlags = [3]u8{ c.b3_inverseConcaveEdge1, c.b3_inverseConcaveEdge2, c.b3_inverseConcaveEdge3 };
            flag1.* |= edgeFlags[edge.triangleEdgeIndex1];
            flag2.* |= edgeFlags[edge.triangleEdgeIndex2];
        }
    }

    const paddedAngleCount = (angleCount + 3) & ~@as(usize, 3);
    base.assert(paddedAngleCount <= angleYs.len);
    for (angleCount..paddedAngleCount) |i| {
        angleYs[i] = 0.0;
        angleXs[i] = 0.0;
        angleLengthSqs[i] = 0.0;
    }

    var i: usize = 0;
    while (i < angleCount) : (i += 4) {
        const ys: W4 = angleYs[i..][0..4].*;
        const xs: W4 = angleXs[i..][0..4].*;
        const lengthSqs: W4 = angleLengthSqs[i..][0..4].*;
        const x = xs * @sqrt(lengthSqs);
        angleYs[i..][0..4].* = atan2W4(ys, x);
    }

    for (0..angleCount) |k| {
        const quantized = b3QuantizeEdgeAngle(angleYs[k]);
        edgeAngles[@intCast(angleSlots[2 * k + 0])] = quantized;
        edgeAngles[@intCast(angleSlots[2 * k + 1])] = quantized;
    }

    free(angleSlots);
    free(angleLengthSqs);
    free(angleXs);
    free(angleYs);

    const vertexFlags = blobArray(u8, mesh, mesh.vertexFlagOffset).?;

    @memset(vertexFlags[0..@intCast(mesh.vertexCount)], c.b3_flatVertex);

    // Vertex flags for ghost collision handling.
    for (0..@intCast(triangleCount)) |t| {
        const indices = [3]c_int{ triangles[t].index1, triangles[t].index2, triangles[t].index3 };
        for (0..3) |k| {
            const angle = edgeAngles[3 * t + k];
            const a: usize = @intCast(indices[k]);
            const b: usize = @intCast(indices[if (k < 2) k + 1 else 0]);

            // Edge not flat?
            if (angle != 0) {
                vertexFlags[a] &= ~@as(u8, c.b3_flatVertex);
                vertexFlags[b] &= ~@as(u8, c.b3_flatVertex);
            }

            // Edge concave?
            if (angle < 0 and angle != c.B3_BOUNDARY_EDGE_ANGLE) {
                vertexFlags[a] |= @as(u8, c.b3_concaveVertex);
                vertexFlags[b] |= @as(u8, c.b3_concaveVertex);
            }
        }
    }

    free(edges);
}

/// Push the ring entry directions of a vertex to the encoder. Returns the cliff count.
fn buildVertexRing(mesh: *const MeshData, normals: []const Vec3, fan: []const c_int, vertex: c_int, stamps: []c_int, encoder: *RingEncoder) c_int {
    const triangles = c.b3GetMeshTriangles(mesh);
    const vertices = c.b3GetMeshVertices(mesh);
    const edgeAngles = c.b3GetMeshEdgeAngles(mesh);

    for (fan) |triangleIndex| {
        const triangle = triangles[@intCast(triangleIndex)];
        const indices = [3]c_int{ triangle.index1, triangle.index2, triangle.index3 };
        const k: usize = if (indices[0] == vertex) 0 else if (indices[1] == vertex) 1 else 2;

        // The other vertex indices on this triangle that are not the input vertex index.
        const others = [2]c_int{ indices[if (k < 2) k + 1 else 0], indices[if (k > 0) k - 1 else 2] };

        for (others) |other| {
            if (stamps[@intCast(other)] == vertex) continue;

            stamps[@intCast(other)] = vertex;

            // This encodes every edge. The intersection of all planes perpendicular to the edge axis builds
            // the Voronoi region. That process can identify edges that don't contribute to the Voronoi region.
            // That culling could save storage but is skipped for simplicity.
            pushRingEntry(encoder, c.b3Sub(vertices[@intCast(other)], vertices[@intCast(vertex)]));
        }
    }

    var cliffCount: c_int = 0;
    for (fan) |triangleIndex| {
        const triangle = triangles[@intCast(triangleIndex)];
        const indices = [3]c_int{ triangle.index1, triangle.index2, triangle.index3 };
        const k: c_int = if (indices[0] == vertex) 0 else if (indices[1] == vertex) 1 else 2;
        const edgeIndices = [2]c_int{ k, if (k > 0) k - 1 else 2 };

        for (edgeIndices) |edgeIndex| {
            if (edgeAngles[@intCast(3 * triangleIndex + edgeIndex)] != c.B3_BOUNDARY_EDGE_ANGLE) continue;

            // The cliff is a 90 degree drop.
            pushRingEntry(encoder, c.b3Neg(normals[@intCast(triangleIndex)]));
            cliffCount += 1;
        }
    }

    return cliffCount;
}

/// Build a neighbor angle ring for each vertex. Used to mitigate ghost collisions with minimal tolerances
/// and fudge factors. Grows the blob: returns a new allocation and frees the input.
fn appendVertexRings(mesh: *MeshData, normals: []const Vec3) *MeshData {
    const triangles = c.b3GetMeshTriangles(mesh);
    const vertexFlags = c.b3GetMeshVertexFlags(mesh);
    base.assert(vertexFlags != null);

    const vertexCount = mesh.vertexCount;
    const triangleCount = mesh.triangleCount;
    const vertexTotal: usize = @intCast(vertexCount);

    // Triangle fan counts per vertex via counting sort and prefix sum.
    const fanStarts = alloc(c_int, vertexCount + 1);

    // Sub-arrays of triangle fans for each vertex.
    const fans = alloc(c_int, 3 * triangleCount);

    // Cursors for walking fan sub-arrays.
    const cursors = alloc(c_int, vertexCount);

    // Edge stamps to avoid visiting the same edge twice when
    // iterating triangles.
    const stamps = alloc(c_int, vertexCount);

    // Byte offsets for each sub-array of ring entries per vertex.
    const ringStarts = alloc(c_int, vertexCount + 1);

    // Counting sort
    @memset(fanStarts, 0);
    for (0..@intCast(triangleCount)) |i| {
        fanStarts[@intCast(triangles[i].index1 + 1)] += 1;
        fanStarts[@intCast(triangles[i].index2 + 1)] += 1;
        fanStarts[@intCast(triangles[i].index3 + 1)] += 1;
    }

    for (0..vertexTotal) |i| {
        fanStarts[i + 1] += fanStarts[i];
    }

    @memcpy(cursors, fanStarts[0..vertexTotal]);
    for (0..@intCast(triangleCount)) |i| {
        inline for (.{ "index1", "index2", "index3" }) |field| {
            const cursor = &cursors[@intCast(@field(triangles[i], field))];
            fans[@intCast(cursor.*)] = @intCast(i);
            cursor.* += 1;
        }
    }

    @memset(stamps, c.B3_NULL_INDEX);

    // Hey dude, I got an offset to the array of offsets.
    const startsOffset: usize = @intCast(mesh.byteCount);

    // After the array of offsets, the ring sub-arrays begin.
    const ringOffset = startsOffset + c.b3AlignUp8((vertexTotal + 1) * @sizeOf(c_int));

    // Upper bound on entries: two edges per fan triangle and two cliffs per boundary edge.
    const edgeAngles = c.b3GetMeshEdgeAngles(mesh);
    var entryBound: c_int = 0;
    for (0..vertexTotal) |i| {
        if ((vertexFlags[i] & @as(u8, c.b3_flatVertex)) == 0) {
            entryBound += 2 * (fanStarts[i + 1] - fanStarts[i]);
        }
    }

    for (0..@intCast(3 * triangleCount)) |i| {
        if (edgeAngles[i] == c.B3_BOUNDARY_EDGE_ANGLE) {
            entryBound += 2;
        }
    }

    const capacity = (entryBound + 3) & ~@as(c_int, 3);
    var encoder = RingEncoder{
        .x = alloc(f32, capacity),
        .y = alloc(f32, capacity),
        .z = alloc(f32, capacity),
        .entries = alloc(VertexRingEntry, capacity),
        .count = 0,
    };

    const entryStarts = alloc(c_int, vertexCount + 1);
    const cliffCounts = alloc(c_int, vertexCount);

    // The vertex ring offset for the current vertex.
    var offset: usize = ringOffset;

    for (0..vertexTotal) |i| {
        ringStarts[i] = @intCast(offset);
        entryStarts[i] = @intCast(encoder.count);
        cliffCounts[i] = 0;
        if (vertexFlags[i] & @as(u8, c.b3_flatVertex) != 0) {
            // Flat vertices don't store ring data.
            continue;
        }

        const fan = fans[@intCast(fanStarts[i])..@intCast(fanStarts[i + 1])];
        cliffCounts[i] = buildVertexRing(mesh, normals, fan, @intCast(i), stamps, &encoder);
        const entryCount: usize = encoder.count - @as(usize, @intCast(entryStarts[i]));
        offset += @sizeOf(VertexRing) + entryCount * @sizeOf(VertexRingEntry);
    }

    ringStarts[vertexTotal] = @intCast(offset);
    entryStarts[vertexTotal] = @intCast(encoder.count);

    encodeRingEntries(&encoder);

    // We now have the required space, grow the blob.
    const byteCount = ringOffset + c.b3AlignUp8(offset - ringOffset);
    const oldByteCount: usize = @intCast(mesh.byteCount);
    const resultBytes: [*]u8 = @ptrCast(c.b3Alloc(byteCount).?);
    @memset(resultBytes[0..byteCount], 0);
    @memcpy(resultBytes[0..oldByteCount], @as([*]const u8, @ptrCast(mesh))[0..oldByteCount]);
    c.b3Free(mesh, oldByteCount);

    const result: *MeshData = @ptrCast(@alignCast(resultBytes));
    result.byteCount = @intCast(byteCount);
    result.vertexRingOffset = @intCast(startsOffset);

    // Copy the ring sub-array offsets per vertex. The vertexCount + 1 entry is the end offset.
    @memcpy(resultBytes[startsOffset..][0 .. (vertexTotal + 1) * @sizeOf(c_int)], std.mem.sliceAsBytes(ringStarts));

    for (0..vertexTotal) |i| {
        if (ringStarts[i + 1] == ringStarts[i]) continue;

        const ring: [*]VertexRing = @ptrCast(@alignCast(resultBytes + @as(usize, @intCast(ringStarts[i]))));
        base.assert(cliffCounts[i] <= std.math.maxInt(u16));
        ring[0] = @intCast(cliffCounts[i]);

        const first: usize = @intCast(entryStarts[i]);
        const entryCount: usize = @intCast(entryStarts[i + 1] - entryStarts[i]);
        @memcpy((ring + 1)[0..entryCount], encoder.entries[first..][0..entryCount]);
    }

    free(cliffCounts);
    free(entryStarts);
    free(encoder.entries);
    free(encoder.z);
    free(encoder.y);
    free(encoder.x);
    free(ringStarts);
    free(stamps);
    free(cursors);
    free(fans);
    free(fanStarts);

    return result;
}

// ---------------------------------------------------------------------------
// Mesh creation.

pub export fn b3CreateGridMesh(xCount: c_int, zCount: c_int, cellWidth: f32, materialCount: c_int, identifyEdges: bool) ?*MeshData {
    base.assert(0 <= materialCount and materialCount <= std.math.maxInt(u8));

    // Create vertices
    const vertexCount = (xCount + 1) * (zCount + 1);

    var vertices: DynArray(Vec3) = .{};
    array.resize(&vertices, vertexCount);
    var index: c_int = 0;

    const xWidth = cellWidth * @as(f32, @floatFromInt(xCount));
    const zWidth = cellWidth * @as(f32, @floatFromInt(zCount));

    var x = -0.5 * xWidth;
    var ix: c_int = 0;
    while (ix <= xCount) : (ix += 1) {
        var z = -0.5 * zWidth;
        var iz: c_int = 0;
        while (iz <= zCount) : (iz += 1) {
            vertices.data[@intCast(index)] = .{ .x = x, .y = 0.0, .z = z };
            z += cellWidth;
            index += 1;
        }
        x += cellWidth;
    }
    base.assert(index == vertexCount);

    // Triangles
    const triangleCount = 2 * xCount * zCount;

    var indices: c.b3DynamicArray_int = .{};
    array.resize(&indices, 3 * triangleCount);

    var materialIndices: DynArray(u8) = .{};
    array.resize(&materialIndices, triangleCount);

    var materialIndex: c_int = 0;
    index = 0;
    ix = 0;
    while (ix < xCount) : (ix += 1) {
        var iz: c_int = 0;
        while (iz < zCount) : (iz += 1) {
            const index1 = iz + (zCount + 1) * ix;
            const index2 = index1 + 1;
            const index3 = index2 + (zCount + 1);
            const index4 = index3 - 1;

            base.assert(index1 < vertexCount);
            base.assert(index2 < vertexCount);
            base.assert(index3 < vertexCount);
            base.assert(index4 < vertexCount);

            const at: usize = @intCast(index);
            indices.data[at + 0] = index1;
            indices.data[at + 1] = index2;
            indices.data[at + 2] = index3;

            indices.data[at + 3] = index3;
            indices.data[at + 4] = index4;
            indices.data[at + 5] = index1;

            if (materialCount > 0) {
                const material: u8 = @intCast(@rem(materialIndex, materialCount));
                materialIndices.data[@intCast(2 * materialIndex + 0)] = material;
                materialIndices.data[@intCast(2 * materialIndex + 1)] = material;
            }

            materialIndex += 1;
            index += 6;
        }
    }
    base.assert(index == 3 * triangleCount);

    var def = std.mem.zeroes(c.b3MeshDef);
    def.vertexCount = vertices.count;
    def.vertices = vertices.data;
    def.triangleCount = @divTrunc(indices.count, 3);
    def.indices = indices.data;
    def.materialIndices = if (materialCount > 0) materialIndices.data else null;
    def.useMedianSplit = true;
    def.identifyEdges = identifyEdges;

    const meshData = c.b3CreateMesh(&def, null, 0);

    array.destroy(&indices);
    array.destroy(&vertices);
    array.destroy(&materialIndices);

    return meshData;
}

pub export fn b3CreateWaveMesh(xCount: c_int, zCount: c_int, cellWidth: f32, amplitude: f32, rowFrequency: f32, columnFrequency: f32) ?*MeshData {
    // Create vertices
    const vertexCount = (xCount + 1) * (zCount + 1);

    var vertices: DynArray(Vec3) = .{};
    array.resize(&vertices, vertexCount);
    var index: c_int = 0;

    const xWidth = cellWidth * @as(f32, @floatFromInt(xCount));
    const zWidth = cellWidth * @as(f32, @floatFromInt(zCount));

    const omegaZ = 2.0 * c.B3_PI * rowFrequency * cellWidth;
    const omegaX = 2.0 * c.B3_PI * columnFrequency * cellWidth;

    var x = -0.5 * xWidth;
    var ix: c_int = 0;
    while (ix <= xCount) : (ix += 1) {
        const rowHeight = c.b3ComputeCosSin(omegaX * @as(f32, @floatFromInt(ix))).sine;

        var z = -0.5 * zWidth;
        var iz: c_int = 0;
        while (iz <= zCount) : (iz += 1) {
            const columnHeight = c.b3ComputeCosSin(omegaZ * @as(f32, @floatFromInt(iz))).sine;

            const y = amplitude * rowHeight * columnHeight;
            vertices.data[@intCast(index)] = .{ .x = x, .y = y, .z = z };
            z += cellWidth;
            index += 1;
        }
        x += cellWidth;
    }
    base.assert(index == vertexCount);

    // Triangles
    const triangleCount = 2 * xCount * zCount;

    var indices: c.b3DynamicArray_int = .{};
    array.resize(&indices, 3 * triangleCount);

    index = 0;
    ix = 0;
    while (ix < xCount) : (ix += 1) {
        var iz: c_int = 0;
        while (iz < zCount) : (iz += 1) {
            const index1 = iz + (zCount + 1) * ix;
            const index2 = index1 + 1;
            const index3 = index2 + (zCount + 1);
            const index4 = index3 - 1;

            base.assert(index1 < vertexCount);
            base.assert(index2 < vertexCount);
            base.assert(index3 < vertexCount);
            base.assert(index4 < vertexCount);

            const at: usize = @intCast(index);
            indices.data[at + 0] = index1;
            indices.data[at + 1] = index2;
            indices.data[at + 2] = index3;

            indices.data[at + 3] = index3;
            indices.data[at + 4] = index4;
            indices.data[at + 5] = index1;

            index += 6;
        }
    }
    base.assert(index == 3 * triangleCount);

    var def = std.mem.zeroes(c.b3MeshDef);
    def.vertexCount = vertices.count;
    def.vertices = vertices.data;
    def.triangleCount = @divTrunc(indices.count, 3);
    def.indices = indices.data;
    def.useMedianSplit = true;
    def.identifyEdges = true;

    const meshData = c.b3CreateMesh(&def, null, 0);

    array.destroy(&indices);
    array.destroy(&vertices);

    return meshData;
}

pub export fn b3CreateTorusMesh(radialResolution: c_int, tubularResolution: c_int, radius: f32, thickness: f32) ?*MeshData {
    // Create vertices
    var vertices: DynArray(Vec3) = .{};

    var radialIndex: c_int = 0;
    while (radialIndex < radialResolution) : (radialIndex += 1) {
        var tubularIndex: c_int = 0;
        while (tubularIndex < tubularResolution) : (tubularIndex += 1) {
            const u = @as(f32, @floatFromInt(tubularIndex)) / @as(f32, @floatFromInt(tubularResolution)) * c.B3_TWO_PI;
            const v = @as(f32, @floatFromInt(radialIndex)) / @as(f32, @floatFromInt(radialResolution)) * c.B3_TWO_PI;

            const x = (radius + thickness * c.b3Cos(v)) * c.b3Cos(u);
            const y = (radius + thickness * c.b3Cos(v)) * c.b3Sin(u);
            const z = thickness * c.b3Sin(v);

            array.push(&vertices, .{ .x = x, .y = y, .z = z });
        }
    }

    // Triangles
    var indices: c.b3DynamicArray_int = .{};
    var radialIndex1: c_int = 0;
    while (radialIndex1 < radialResolution) : (radialIndex1 += 1) {
        const radialIndex2 = @rem(radialIndex1 + 1, radialResolution);
        var tubularIndex1: c_int = 0;
        while (tubularIndex1 < tubularResolution) : (tubularIndex1 += 1) {
            const tubularIndex2 = @rem(tubularIndex1 + 1, tubularResolution);
            const index1 = radialIndex1 * tubularResolution + tubularIndex1;
            const index2 = radialIndex1 * tubularResolution + tubularIndex2;
            const index3 = radialIndex2 * tubularResolution + tubularIndex2;
            const index4 = radialIndex2 * tubularResolution + tubularIndex1;

            array.push(&indices, index1);
            array.push(&indices, index2);
            array.push(&indices, index3);

            array.push(&indices, index3);
            array.push(&indices, index4);
            array.push(&indices, index1);
        }
    }

    var def = std.mem.zeroes(c.b3MeshDef);
    def.vertexCount = vertices.count;
    def.vertices = vertices.data;
    def.triangleCount = @divTrunc(indices.count, 3);
    def.indices = indices.data;
    def.useMedianSplit = false;
    def.identifyEdges = true;

    const meshData = c.b3CreateMesh(&def, null, 0);

    array.destroy(&vertices);
    array.destroy(&indices);
    return meshData;
}

/// The eight corners shared by the box meshes, translated by center.
fn boxCorners(center: Vec3, x: f32, y: f32, z: f32) [8]Vec3 {
    var vertices = [8]Vec3{
        .{ .x = x, .y = y, .z = z },  .{ .x = -x, .y = y, .z = z },  .{ .x = -x, .y = -y, .z = z },  .{ .x = x, .y = -y, .z = z },
        .{ .x = x, .y = y, .z = -z }, .{ .x = -x, .y = y, .z = -z }, .{ .x = -x, .y = -y, .z = -z }, .{ .x = x, .y = -y, .z = -z },
    };

    for (&vertices) |*vertex| {
        vertex.* = c.b3Add(vertex.*, center);
    }
    return vertices;
}

/// b3CreateBoxMesh and b3CreatePlatformMesh share these outward facing triangles.
const box_indices = [36]c_int{
    0, 1, 3, 1, 2, 3, // front
    0, 4, 1, 1, 4, 5, // top
    0, 3, 7, 4, 0, 7, // right
    4, 7, 5, 6, 5, 7, // back
    1, 5, 2, 6, 2, 5, // left
    3, 2, 7, 6, 7, 2, // bottom
};

fn createEightVertexMesh(vertices: *[8]Vec3, indices: *const [36]c_int, useMedianSplit: bool, identifyEdges: bool) ?*MeshData {
    var def = std.mem.zeroes(c.b3MeshDef);
    def.vertexCount = 8;
    def.vertices = vertices;
    def.triangleCount = 12;
    def.indices = @constCast(indices);
    def.useMedianSplit = useMedianSplit;
    def.identifyEdges = identifyEdges;

    return c.b3CreateMesh(&def, null, 0);
}

pub export fn b3CreateBoxMesh(center: Vec3, extent: Vec3, identifyEdges: bool) ?*MeshData {
    var vertices = boxCorners(center, extent.x, extent.y, extent.z);
    return createEightVertexMesh(&vertices, &box_indices, false, identifyEdges);
}

pub export fn b3CreateHollowBoxMesh(center: Vec3, extent: Vec3) ?*MeshData {
    var vertices = boxCorners(center, extent.x, extent.y, extent.z);

    // Inward facing.
    const indices = [36]c_int{
        3, 1, 0, 3, 2, 1, // front
        1, 4, 0, 5, 4, 1, // top
        7, 3, 0, 7, 0, 4, // right
        5, 7, 4, 7, 5, 6, // back
        2, 5, 1, 5, 2, 6, // left
        7, 2, 3, 2, 7, 6, // bottom
    };

    return createEightVertexMesh(&vertices, &indices, false, true);
}

pub export fn b3CreatePlatformMesh(center: Vec3, height: f32, topWidth: f32, bottomWidth: f32) ?*MeshData {
    const hb = 0.5 * bottomWidth;
    const ht = 0.5 * topWidth;
    const hy = 0.5 * height;
    var vertices = [8]Vec3{
        .{ .x = ht, .y = hy, .z = ht },  .{ .x = -ht, .y = hy, .z = ht },  .{ .x = -hb, .y = -hy, .z = hb },  .{ .x = hb, .y = -hy, .z = hb },
        .{ .x = ht, .y = hy, .z = -ht }, .{ .x = -ht, .y = hy, .z = -ht }, .{ .x = -hb, .y = -hy, .z = -hb }, .{ .x = hb, .y = -hy, .z = -hb },
    };

    for (&vertices) |*vertex| {
        vertex.* = c.b3Add(vertex.*, center);
    }

    return createEightVertexMesh(&vertices, &box_indices, true, true);
}

fn copyVerticesWithStride(dst: [*]Vec3, src: [*c]const Vec3, count: c_int, stride: usize) void {
    const n: usize = @intCast(count);
    if (stride == @sizeOf(Vec3)) {
        @memcpy(dst[0..n], src[0..n]);
        return;
    }

    for (0..n) |i| {
        dst[i] = getStridedVertex(src, @intCast(i), stride);
    }
}

/// todo this should fail if the mesh has a height greater than B3_MESH_STACK_SIZE
pub export fn b3CreateMesh(def: *const c.b3MeshDef, degenerateTriangleIndices: [*c]c_int, degenerateCapacity: c_int) ?*MeshData {
    if (def.stride != 0 and (def.stride < @sizeOf(Vec3) or max_stride < def.stride)) return null;

    if ((def.stride & 3) != 0) return null;

    if (def.vertexCount < 3 or def.vertices == null or def.triangleCount <= 0 or def.indices == null) return null;

    var triangleCount = def.triangleCount;
    if (triangleCount == 0) return null;

    var vertexCount = def.vertexCount;
    const stride: usize = if (def.stride == 0) @sizeOf(Vec3) else def.stride;

    var meshBounds = c.B3_BOUNDS3_EMPTY;

    // Clone indices and vertices to support welding
    var indices: c.b3DynamicArray_int = .{};
    array.createN(&indices, 3 * triangleCount);

    var vertices: DynArray(Vec3) = .{};
    array.createN(&vertices, vertexCount);

    if (def.weldVertices and def.weldTolerance > 0.0) {
        array.resize(&vertices, vertexCount);
        array.resize(&indices, 3 * triangleCount);

        const data = WeldData{
            .srcVertices = def.vertices,
            .srcIndices = def.indices,
            .dstVertices = vertices.data,
            .dstIndices = indices.data,
            .vertexCount = vertexCount,
            .indexCount = 3 * triangleCount,
            .stride = stride,
        };

        vertices.count = weldVertices(&data, def.weldTolerance);
        vertexCount = vertices.count;
        base.assert(vertexCount <= def.vertexCount);
    } else {
        vertices.count = vertexCount;
        copyVerticesWithStride(vertices.data, def.vertices, vertexCount, stride);
        array.append(&indices, def.indices, 3 * triangleCount);
    }

    var primitives: DynArray(Primitive) = .{};
    array.createN(&primitives, triangleCount);
    var degenerateCount: c_int = 0;
    const minArea = 0.01 * linearSlop() * linearSlop();
    var surfaceArea: f32 = 0.0;
    var materialCount: c_int = 1;
    const clockWise = def.clockWiseWinding;

    var index: c_int = 0;
    while (index < triangleCount) : (index += 1) {
        const at: usize = @intCast(3 * index);
        const index1 = indices.data[at + 0];
        const index2 = indices.data[at + 1];
        const index3 = indices.data[at + 2];

        base.assert(0 <= index1 and index1 < vertexCount);
        base.assert(0 <= index2 and index2 < vertexCount);
        base.assert(0 <= index3 and index3 < vertexCount);

        const vertex1 = vertices.data[@intCast(index1)];
        const vertex2 = vertices.data[@intCast(index2)];
        const vertex3 = vertices.data[@intCast(index3)];

        const normal = c.b3Cross(c.b3Sub(vertex2, vertex1), c.b3Sub(vertex3, vertex1));
        const area = 0.5 * c.b3Length(normal);

        if (area < minArea) {
            if (index1 != index2 and index1 != index3 and index2 != index3) {
                if (degenerateTriangleIndices != null and degenerateCount < degenerateCapacity) {
                    degenerateTriangleIndices[@intCast(degenerateCount)] = index;
                }

                degenerateCount += 1;
            }

            continue;
        }

        surfaceArea += area;

        const box = AABB{
            .lowerBound = c.b3Min(vertex1, c.b3Min(vertex2, vertex3)),
            .upperBound = c.b3Max(vertex1, c.b3Max(vertex2, vertex3)),
        };

        const center = c.b3AABB_Center(box);

        array.push(&primitives, .{ .aabb = box, .center = center, .triangleIndex = index, .binIndex = .{ 0, 0, 0 } });

        if (def.materialIndices != null) {
            materialCount = c.b3MaxInt(materialCount, @as(c_int, def.materialIndices[@intCast(index)]) + 1);
        }

        meshBounds = c.b3AABB_Union(meshBounds, box);
    }

    // Update triangle count due to degenerates being skipped
    triangleCount = primitives.count;
    const triangleTotal: usize = @intCast(triangleCount);

    if (c.b3IsSaneAABB(meshBounds) == false) {
        array.destroy(&primitives);
        array.destroy(&indices);
        array.destroy(&vertices);
        return null;
    }

    // Build the tree (this reorders the builder triangles)
    var tempNodes: NodeArray = .{};
    array.createN(&tempNodes, 2 * triangleCount - 1);

    var treeHeight: c_int = 0;
    _ = buildRecursive(&tempNodes, primitives.data[0..triangleTotal], 0, def.useMedianSplit, &treeHeight);

    // Allocate the mesh
    const nodeTotal: usize = @intCast(tempNodes.count);
    const vertexTotal: usize = @intCast(vertexCount);
    var byteCount: usize = c.b3AlignUp8(@sizeOf(MeshData));
    const nodeOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(nodeTotal * @sizeOf(MeshNode));
    const vertexOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(vertexTotal * @sizeOf(Vec3));
    const triangleOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(triangleTotal * @sizeOf(MeshTriangle));
    const materialIndicesOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(triangleTotal * @sizeOf(u8));
    const flagsOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(triangleTotal * @sizeOf(u8));
    var edgeAngleOffset: c_int = 0;
    var vertexFlagOffset: c_int = 0;
    if (def.identifyEdges) {
        edgeAngleOffset = @intCast(byteCount);
        byteCount += c.b3AlignUp8(3 * triangleTotal * @sizeOf(i8));
        vertexFlagOffset = @intCast(byteCount);
        byteCount += c.b3AlignUp8(vertexTotal * @sizeOf(u8));
    }

    const meshBytes: [*]u8 = @ptrCast(c.b3Alloc(byteCount).?);

    // zero initialize for determinism
    @memset(meshBytes[0..byteCount], 0);

    var mesh: *MeshData = @ptrCast(@alignCast(meshBytes));
    mesh.version = c.B3_MESH_VERSION;
    mesh.byteCount = @intCast(byteCount);
    mesh.bounds = meshBounds;
    mesh.surfaceArea = surfaceArea;
    mesh.nodeCount = tempNodes.count;
    mesh.treeHeight = treeHeight;
    mesh.vertexCount = vertexCount;
    mesh.triangleCount = triangleCount;
    mesh.degenerateCount = degenerateCount;
    mesh.nodeOffset = nodeOffset;
    mesh.vertexOffset = vertexOffset;
    mesh.triangleOffset = triangleOffset;
    mesh.materialOffset = materialIndicesOffset;
    mesh.materialCount = materialCount;
    mesh.flagsOffset = flagsOffset;
    mesh.edgeAngleOffset = edgeAngleOffset;
    mesh.vertexFlagOffset = vertexFlagOffset;

    const nodes = blobArray(MeshNode, mesh, mesh.nodeOffset).?;
    const triangles = blobArray(MeshTriangle, mesh, mesh.triangleOffset).?;
    const meshVertices = blobArray(Vec3, mesh, mesh.vertexOffset).?;
    const materialIndices = blobArray(u8, mesh, mesh.materialOffset).?;
    const flags = blobArray(u8, mesh, mesh.flagsOffset).?;

    @memcpy(nodes[0..nodeTotal], tempNodes.data[0..nodeTotal]);
    @memcpy(meshVertices[0..vertexTotal], vertices.data[0..vertexTotal]);

    for (primitives.data[0..triangleTotal], 0..) |primitive, i| {
        const t: usize = @intCast(primitive.triangleIndex);
        const slot1 = 3 * t + 0;
        var slot2 = 3 * t + 1;
        var slot3 = 3 * t + 2;
        if (clockWise) {
            std.mem.swap(usize, &slot2, &slot3);
        }

        triangles[i].index1 = indices.data[slot1];
        triangles[i].index2 = indices.data[slot2];
        triangles[i].index3 = indices.data[slot3];
        flags[i] = 0;

        // Copy material indices if they exist. Otherwise the material indices are all zeroes.
        if (def.materialIndices != null) {
            materialIndices[i] = def.materialIndices[t];
        }
    }

    // Sort triangle in DFS order. Casts and volume queries will return sorted arrays.
    // This also sorts material indices, but not the materials.
    // This can fail if the BVH height is too large.
    const success = sortMeshTriangles(mesh);
    if (success == false) {
        array.destroy(&tempNodes);
        array.destroy(&primitives);
        array.destroy(&indices);
        array.destroy(&vertices);
        c.b3Free(mesh, byteCount);
        return null;
    }

    if (def.identifyEdges) {
        const normals = alloc(Vec3, mesh.triangleCount);

        identifyMeshEdges(mesh, normals);

        mesh = appendVertexRings(mesh, normals);

        free(normals);
    }

    array.destroy(&tempNodes);
    array.destroy(&primitives);
    array.destroy(&indices);
    array.destroy(&vertices);

    mesh.hash = 0;
    mesh.hash = c.b3Hash64NonZero(@ptrCast(mesh), mesh.byteCount);

    return mesh;
}

pub export fn b3DestroyMesh(mesh: *MeshData) void {
    c.b3Free(mesh, @intCast(mesh.byteCount));
}

// ---------------------------------------------------------------------------
// Queries. Node bounds are tested in unscaled mesh space against the query
// bounds scaled by 1 / scale; triangles are collided in scaled space.

pub export fn b3OverlapMesh(shape: *const c.b3Mesh, shapeTransform: c.b3Transform, proxy: *const c.b3ShapeProxy) bool {
    base.assert(proxy.count > 0);
    var cache = std.mem.zeroes(c.b3SimplexCache);

    var buffer: [c.B3_MAX_SHAPE_CAST_POINTS]Vec3 = undefined;
    const localProxy = c.b3MakeLocalProxy(proxy, shapeTransform, &buffer);
    const aabb = c.b3ComputeProxyAABB(&localProxy);

    const meshScale = shape.scale;

    // Scale may have reflection so min/max may become invalid when unscaled
    const scale = loadV(meshScale);
    const invScale = one_v / scale;
    const temp1 = invScale * loadV(aabb.lowerBound);
    const temp2 = invScale * loadV(aabb.upperBound);
    const invScaledBoundsMin = minV(temp1, temp2);
    const invScaledBoundsMax = maxV(temp1, temp2);
    const invScaledBoundsCenter = half_v * (invScaledBoundsMin + invScaledBoundsMax);
    const invScaledBoundsExtent = invScaledBoundsMax - invScaledBoundsCenter;

    // The C leaves proxyA unset until the first triangle.
    var input = std.mem.zeroes(c.b3DistanceInput);
    input.proxyB = localProxy;
    input.transform = c.b3Transform_identity;
    input.useRadii = true;

    var count: usize = 0;
    var stack: [mesh_stack_size]*const MeshNode = undefined;
    var node = getRoot(shape.data).?;
    const triangles = c.b3GetMeshTriangles(shape.data);
    const vertices = c.b3GetMeshVertices(shape.data);

    while (true) {
        // Test node overlap in unscaled space
        if (testBoundsOverlap(loadV(node.lowerBound), loadV(node.upperBound), invScaledBoundsMin, invScaledBoundsMax)) {
            if (node.isLeaf()) {
                const triangleOffset: usize = node.triangleOffset;
                for (triangleOffset..triangleOffset + @as(usize, @intCast(node.triangleCount()))) |triangleIndex| {
                    const triangle = triangles[triangleIndex];

                    const vertex1 = vertices[@intCast(triangle.index1)];
                    const vertex2 = vertices[@intCast(triangle.index2)];
                    const vertex3 = vertices[@intCast(triangle.index3)];

                    // Bounding box overlap test in unscaled space
                    if (base.testBoundsTriangleOverlap(invScaledBoundsCenter, invScaledBoundsExtent, loadV(vertex1), loadV(vertex2), loadV(vertex3))) {
                        // Shape-triangle overlap test in scaled space. Winding order doesn't matter.
                        const triangleVertices = [3]Vec3{ c.b3Mul(meshScale, vertex1), c.b3Mul(meshScale, vertex2), c.b3Mul(meshScale, vertex3) };
                        input.proxyA = .{ .points = &triangleVertices, .count = 3, .radius = 0.0 };

                        // reset the cache
                        cache.count = 0;

                        // get distance between triangle and query shape
                        const output = c.b3ShapeDistance(&input, &cache, null, 0);

                        const tolerance = 0.1 * linearSlop();
                        if (output.distance < tolerance) {
                            // overlap detected
                            return true;
                        }
                    }
                }
            } else {
                // Recurse
                base.assert(count <= mesh_stack_size - 1);
                stack[count] = getRightChild(node);
                count += 1;
                node = getLeftChild(node);

                continue;
            }
        }

        if (count == 0) break;
        count -= 1;
        node = stack[count];
    }

    return false;
}

pub export fn b3ComputeMeshAABB(shape: *const MeshData, transform: c.b3Transform, scale: Vec3) AABB {
    const scaledLower = c.b3Mul(scale, shape.bounds.lowerBound);
    const scaledUpper = c.b3Mul(scale, shape.bounds.upperBound);
    const bounds = AABB{ .lowerBound = c.b3Min(scaledLower, scaledUpper), .upperBound = c.b3Max(scaledLower, scaledUpper) };
    return c.b3AABB_Transform(transform, bounds);
}

/// The triangle's vertices in scaled space, wound counter-clockwise: a reflecting scale swaps the second and third.
fn scaledTriangle(vertices: [*c]const Vec3, triangle: MeshTriangle, meshScale: Vec3, ccw: bool) [3]Vec3 {
    const vertex1 = c.b3Mul(meshScale, vertices[@intCast(triangle.index1)]);

    // The CPU should predict this branch
    if (ccw) {
        return .{ vertex1, c.b3Mul(meshScale, vertices[@intCast(triangle.index2)]), c.b3Mul(meshScale, vertices[@intCast(triangle.index3)]) };
    }
    return .{ vertex1, c.b3Mul(meshScale, vertices[@intCast(triangle.index3)]), c.b3Mul(meshScale, vertices[@intCast(triangle.index2)]) };
}

pub export fn b3RayCastMesh(mesh: *const c.b3Mesh, input: *const c.b3RayCastInput) c.b3CastOutput {
    const data = mesh.data;
    const meshScale = mesh.scale;

    var bestOutput = std.mem.zeroes(c.b3CastOutput);
    bestOutput.fraction = input.maxFraction;
    bestOutput.triangleIndex = c.B3_NULL_INDEX;

    var lambda = splatV(input.maxFraction);

    const rayStart = loadV(input.origin);
    const rayDelta = loadV(input.translation);

    const scale = loadV(meshScale);
    const invScale = one_v / scale;
    const ccw = meshScale.x * meshScale.y * meshScale.z > 0.0;

    // Use the inverse scaled ray for traversal of the BVH
    const invScaledRayStart = invScale * rayStart;
    const invScaledRayDelta = invScale * rayDelta;
    var invScaledRayEnd = invScaledRayStart + lambda * invScaledRayDelta;
    var invScaledRayMin = minV(invScaledRayStart, invScaledRayEnd);
    var invScaledRayMax = maxV(invScaledRayStart, invScaledRayEnd);

    var count: usize = 0;
    var stack: [mesh_stack_size]*const MeshNode = undefined;
    var node = getRoot(data).?;
    const triangles = c.b3GetMeshTriangles(data);
    const vertices = c.b3GetMeshVertices(data);
    const materialIndices = c.b3GetMeshMaterialIndices(data);

    while (true) {
        // Test node/ray overlap using SAT
        const nodeMin = loadV(node.lowerBound);
        const nodeMax = loadV(node.upperBound);
        if (testBoundsOverlap(nodeMin, nodeMax, invScaledRayMin, invScaledRayMax) and
            testBoundsRayOverlap(nodeMin, nodeMax, invScaledRayStart, invScaledRayDelta))
        {
            // SAT: The node and ray overlap - process leaf node or recurse
            if (node.isLeaf()) {
                const triangleOffset: usize = node.triangleOffset;
                for (triangleOffset..triangleOffset + @as(usize, @intCast(node.triangleCount()))) |triangleIndex| {
                    // Collide ray with triangle in scaled space
                    const vertex1, const vertex2, const vertex3 = scaledTriangle(vertices, triangles[triangleIndex], meshScale, ccw);

                    const alpha = base.intersectRayTriangle(rayStart, rayDelta, loadV(vertex1), loadV(vertex2), loadV(vertex3));
                    base.assert(0 <= alpha and alpha <= 1.0);

                    if (alpha < bestOutput.fraction) {
                        const edge1 = c.b3Sub(vertex2, vertex1);
                        const edge2 = c.b3Sub(vertex3, vertex1);
                        bestOutput.normal = c.b3Normalize(c.b3Cross(edge1, edge2));
                        bestOutput.point = c.b3Add(input.origin, c.b3MulSV(alpha, input.translation));
                        bestOutput.fraction = alpha;
                        bestOutput.triangleIndex = @intCast(triangleIndex);
                        bestOutput.materialIndex = materialIndices[triangleIndex];
                        bestOutput.hit = true;

                        // Update ray bounds in unscaled space
                        lambda = splatV(alpha);
                        invScaledRayEnd = invScaledRayStart + lambda * invScaledRayDelta;
                        invScaledRayMin = minV(invScaledRayStart, invScaledRayEnd);
                        invScaledRayMax = maxV(invScaledRayStart, invScaledRayEnd);
                    }
                }
            } else {
                // Determine traversal order (front -> back) and recurse
                base.assert(count <= mesh_stack_size - 1);
                if (getV(invScaledRayDelta, node.axis()) > 0.0) {
                    stack[count] = getRightChild(node);
                    node = getLeftChild(node);
                } else {
                    stack[count] = getLeftChild(node);
                    node = getRightChild(node);
                }
                count += 1;

                continue;
            }
        }

        if (count == 0) break;
        count -= 1;
        node = stack[count];
    }

    return bestOutput;
}

pub export fn b3ShapeCastMesh(mesh: *const c.b3Mesh, input: *const c.b3ShapeCastInput) c.b3CastOutput {
    const data = mesh.data;
    const meshScale = mesh.scale;

    var bestOutput = std.mem.zeroes(c.b3CastOutput);
    bestOutput.fraction = input.maxFraction;
    bestOutput.triangleIndex = c.B3_NULL_INDEX;

    var lambda = splatV(input.maxFraction);

    const shapeBounds = c.b3MakeAABB(input.proxy.points, input.proxy.count, input.proxy.radius);
    const center = c.b3AABB_Center(shapeBounds);
    const extents = c.b3AABB_Extents(shapeBounds);
    const shapeExtent = loadV(extents);

    const rayStart = loadV(center);
    const rayDelta = loadV(input.translation);
    var rayEnd = rayStart + lambda * rayDelta;
    var rayMin = minV(rayStart, rayEnd);
    var rayMax = maxV(rayStart, rayEnd);

    const scale = loadV(meshScale);
    const invScale = one_v / scale;
    const absInvScale = absV(invScale);
    const ccw = meshScale.x * meshScale.y * meshScale.z > 0.0;

    // Use the inverse scaled shape cast for traversal of the BVH
    const invScaledRayStart = invScale * rayStart;
    const invScaledRayDelta = invScale * rayDelta;
    var invScaledRayEnd = invScaledRayStart + lambda * invScaledRayDelta;
    var invScaledRayMin = minV(invScaledRayStart, invScaledRayEnd);
    var invScaledRayMax = maxV(invScaledRayStart, invScaledRayEnd);
    const invScaledShapeExtent = absInvScale * shapeExtent;

    var count: usize = 0;
    var stack: [mesh_stack_size]*const MeshNode = undefined;
    var node = getRoot(data).?;
    const triangles = c.b3GetMeshTriangles(data);
    const vertices = c.b3GetMeshVertices(data);
    const materialIndices = c.b3GetMeshMaterialIndices(data);

    while (true) {
        // Test node/ray overlap using SAT in unscaled space
        const nodeMin = loadV(node.lowerBound) - invScaledShapeExtent;
        const nodeMax = loadV(node.upperBound) + invScaledShapeExtent;

        if (testBoundsOverlap(nodeMin, nodeMax, invScaledRayMin, invScaledRayMax) and
            testBoundsRayOverlap(nodeMin, nodeMax, invScaledRayStart, invScaledRayDelta))
        {
            // SAT: The node and ray overlap - process leaf node or recurse
            if (node.isLeaf()) {
                const triangleOffset: usize = node.triangleOffset;
                for (triangleOffset..triangleOffset + @as(usize, @intCast(node.triangleCount()))) |triangleIndex| {
                    // Collide shape with triangle in scaled space
                    const vertex1, const vertex2, const vertex3 = scaledTriangle(vertices, triangles[triangleIndex], meshScale, ccw);

                    const v1 = loadV(vertex1);
                    const v2 = loadV(vertex2);
                    const v3 = loadV(vertex3);

                    const triangleMin = minV(v1, minV(v2, v3)) - shapeExtent;
                    const triangleMax = maxV(v1, maxV(v2, v3)) + shapeExtent;

                    // Test extended triangle vs ray bounds overlap in scaled space. Skip edge tests.
                    const overlap = testBoundsOverlap(triangleMin, triangleMax, rayMin, rayMax);
                    if (overlap == false) continue;

                    // This test is in scaled space. vertices and center are scaled.
                    const signedVolume = c.b3SignedVolume(vertex1, vertex2, vertex3, center);
                    if (signedVolume < 0.0) {
                        // Backside
                        continue;
                    }

                    // Collide shape with triangle in scaled space.
                    const origin = vertex1;
                    const triangleVertices = [3]Vec3{ c.b3Vec3_zero, c.b3Sub(vertex2, origin), c.b3Sub(vertex3, origin) };
                    const shiftedOrigin = c.b3Transform{ .p = c.b3Neg(origin), .q = c.b3Quat_identity };

                    var pairInput = std.mem.zeroes(c.b3ShapeCastPairInput);
                    pairInput.proxyA = .{ .points = &triangleVertices, .count = 3, .radius = 0.0 };
                    pairInput.proxyB = input.proxy;
                    pairInput.transform = shiftedOrigin;
                    pairInput.maxFraction = bestOutput.fraction;
                    pairInput.translationB = input.translation;
                    pairInput.canEncroach = input.canEncroach;

                    var pairOutput = c.b3ShapeCast(&pairInput);

                    if (pairOutput.hit) {
                        pairOutput.point = c.b3Add(pairOutput.point, origin);

                        bestOutput = pairOutput;
                        bestOutput.triangleIndex = @intCast(triangleIndex);
                        bestOutput.materialIndex = materialIndices[triangleIndex];

                        // Update ray bounds in scaled space
                        lambda = splatV(pairOutput.fraction);
                        rayEnd = rayStart + lambda * rayDelta;
                        rayMin = minV(rayStart, rayEnd);
                        rayMax = maxV(rayStart, rayEnd);

                        // Ray bounds in unscaled space
                        invScaledRayEnd = invScaledRayStart + lambda * invScaledRayDelta;
                        invScaledRayMin = minV(invScaledRayStart, invScaledRayEnd);
                        invScaledRayMax = maxV(invScaledRayStart, invScaledRayEnd);
                    }
                }
            } else {
                // Determine traversal order (front -> back) and recurse
                base.assert(count <= mesh_stack_size - 1);
                if (getV(invScaledRayDelta, node.axis()) > 0.0) {
                    stack[count] = getRightChild(node);
                    node = getLeftChild(node);
                } else {
                    stack[count] = getLeftChild(node);
                    node = getRightChild(node);
                }
                count += 1;

                continue;
            }
        }

        if (count == 0) break;
        count -= 1;
        node = stack[count];
    }

    return bestOutput;
}

pub export fn b3CollideMoverAndMesh(planes: [*]c.b3PlaneResult, capacity: c_int, shape: *const c.b3Mesh, mover: *const c.b3Capsule) c_int {
    if (capacity == 0) return 0;

    var distanceInput = std.mem.zeroes(c.b3DistanceInput);
    // center1 and center2 are adjacent: the capsule's segment as a two point proxy.
    distanceInput.proxyB = .{ .points = &mover.center1, .count = 2, .radius = 0.0 };
    distanceInput.transform = c.b3Transform_identity;
    distanceInput.useRadii = false;

    var cache = std.mem.zeroes(c.b3SimplexCache);
    const radius = mover.radius;
    const center = c.b3Lerp(mover.center1, mover.center2, 0.5);
    const center1 = loadV(mover.center1);
    const center2 = loadV(mover.center2);
    const r = splatV(radius);
    const boundsMin = minV(center1, center2) - r;
    const boundsMax = maxV(center1, center2) + r;

    // Scale may have reflection so min/max may become invalid when unscaled
    const meshScale = shape.scale;
    const ccw = meshScale.x * meshScale.y * meshScale.z > 0.0;
    const scale = loadV(meshScale);
    const invScale = one_v / scale;
    const temp1 = invScale * boundsMin;
    const temp2 = invScale * boundsMax;
    const invScaledBoundsMin = minV(temp1, temp2);
    const invScaledBoundsMax = maxV(temp1, temp2);
    const invScaledBoundsCenter = half_v * (invScaledBoundsMin + invScaledBoundsMax);
    const invScaledBoundsExtent = invScaledBoundsMax - invScaledBoundsCenter;

    var count: usize = 0;
    var stack: [mesh_stack_size]*const MeshNode = undefined;
    var node = getRoot(shape.data).?;
    const triangles = c.b3GetMeshTriangles(shape.data);
    const vertices = c.b3GetMeshVertices(shape.data);
    const materialIndices = c.b3GetMeshMaterialIndices(shape.data);

    var planeCount: c_int = 0;
    while (planeCount < capacity) {
        // Test node overlap in unscaled space
        if (testBoundsOverlap(loadV(node.lowerBound), loadV(node.upperBound), invScaledBoundsMin, invScaledBoundsMax)) {
            if (node.isLeaf()) {
                const triangleOffset: usize = node.triangleOffset;
                for (triangleOffset..triangleOffset + @as(usize, @intCast(node.triangleCount()))) |triangleIndex| {
                    const triangle = triangles[triangleIndex];

                    const vertex1 = vertices[@intCast(triangle.index1)];
                    var vertex2 = vertices[@intCast(triangle.index2)];
                    var vertex3 = vertices[@intCast(triangle.index3)];

                    if (ccw == false) {
                        std.mem.swap(Vec3, &vertex2, &vertex3);
                    }

                    // Test triangle bounds overlap in unscaled space
                    if (base.testBoundsTriangleOverlap(invScaledBoundsCenter, invScaledBoundsExtent, loadV(vertex1), loadV(vertex2), loadV(vertex3))) {
                        // Compute shape distance in scaled space.
                        const triangleVertices = [3]Vec3{ c.b3Mul(meshScale, vertex1), c.b3Mul(meshScale, vertex2), c.b3Mul(meshScale, vertex3) };

                        // Vertices and center are in scaled space.
                        const signedVolume = c.b3SignedVolume(triangleVertices[0], triangleVertices[1], triangleVertices[2], center);
                        if (signedVolume < 0.0) {
                            // Backside
                            continue;
                        }

                        distanceInput.proxyA = .{ .points = &triangleVertices, .count = 3, .radius = 0.0 };

                        // reset the cache
                        cache.count = 0;

                        // get distance between triangle and query shape
                        const distanceOutput = c.b3ShapeDistance(&distanceInput, &cache, null, 0);

                        if (distanceOutput.distance == 0.0) {
                            // deep overlap
                        } else if (distanceOutput.distance <= mover.radius) {
                            const plane = c.b3Plane{ .normal = distanceOutput.normal, .offset = mover.radius - distanceOutput.distance };
                            planes[@intCast(planeCount)] = .{
                                .plane = plane,
                                .point = distanceOutput.pointA,
                                .triangleIndex = @intCast(triangleIndex),
                                .childIndex = 0,
                                .materialIndex = materialIndices[triangleIndex],
                            };
                            planeCount += 1;

                            if (planeCount == capacity) return planeCount;
                        }
                    }
                }
            } else {
                // Recurse
                base.assert(count <= mesh_stack_size - 1);
                stack[count] = getRightChild(node);
                count += 1;
                node = getLeftChild(node);

                continue;
            }
        }

        if (count == 0) break;
        count -= 1;
        node = stack[count];
    }

    return planeCount;
}

pub export fn b3QueryMesh(mesh: *const c.b3Mesh, bounds: AABB, fcn: *const c.b3MeshQueryFcn, context: ?*anyopaque) void {
    const meshScale = mesh.scale;
    const ccw = meshScale.x * meshScale.y * meshScale.z > 0.0;

    // Scale may have reflection so min/max may become invalid when unscaled
    const scale = loadV(meshScale);
    const invScale = one_v / scale;
    const temp1 = invScale * loadV(bounds.lowerBound);
    const temp2 = invScale * loadV(bounds.upperBound);
    const invScaledBoundsMin = minV(temp1, temp2);
    const invScaledBoundsMax = maxV(temp1, temp2);
    const invScaledBoundsCenter = half_v * (invScaledBoundsMin + invScaledBoundsMax);
    const invScaledBoundsExtent = invScaledBoundsMax - invScaledBoundsCenter;

    const data = mesh.data;

    var count: usize = 0;
    var stack: [mesh_stack_size]*const MeshNode = undefined;
    var node = getRoot(data).?;
    const triangles = c.b3GetMeshTriangles(data);
    const vertices = c.b3GetMeshVertices(data);

    // Test node overlap in unscaled space
    if (testBoundsOverlap(loadV(node.lowerBound), loadV(node.upperBound), invScaledBoundsMin, invScaledBoundsMax) == false) {
        return;
    }

    while (true) {
        if (node.isLeaf()) {
            const triangleOffset: usize = node.triangleOffset;
            for (triangleOffset..triangleOffset + @as(usize, @intCast(node.triangleCount()))) |triangleIndex| {
                const triangle = triangles[triangleIndex];

                const vertex1 = vertices[@intCast(triangle.index1)];
                const vertex2 = vertices[@intCast(triangle.index2)];
                const vertex3 = vertices[@intCast(triangle.index3)];

                // Perform triangle overlap test in unscaled space.
                // todo it is possible that some margins are getting scaled
                if (base.testBoundsTriangleOverlap(invScaledBoundsCenter, invScaledBoundsExtent, loadV(vertex1), loadV(vertex2), loadV(vertex3))) {
                    const a, const b, const cv = scaledTriangle(vertices, triangle, meshScale, ccw);

                    const result = fcn(a, b, cv, @intCast(triangleIndex), context);
                    if (result == false) return;
                }
            }
        } else {
            const leftChild = getLeftChild(node);
            const rightChild = getRightChild(node);

            const overlapLeft = testBoundsOverlap(loadV(leftChild.lowerBound), loadV(leftChild.upperBound), invScaledBoundsMin, invScaledBoundsMax);
            const overlapRight = testBoundsOverlap(loadV(rightChild.lowerBound), loadV(rightChild.upperBound), invScaledBoundsMin, invScaledBoundsMax);

            if (overlapLeft) {
                if (overlapRight) {
                    base.assert(count <= mesh_stack_size - 1);
                    stack[count] = rightChild;
                    count += 1;
                }

                node = leftChild;
                continue;
            }

            if (overlapRight) {
                node = rightChild;
                continue;
            }
        }

        if (count == 0) break;
        count -= 1;
        node = stack[count];
    }
}
