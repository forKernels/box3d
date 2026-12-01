//! Port of src/world_snapshot.c: the world snapshot image a recording keyframe
//! holds, written by b3SerializeWorld and restored by b3DeserializeIntoShell.
//! Byte layout and every bounds check are the C's; the image is raw struct
//! bytes, so the layout hash ties it to these exact struct sizes.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

/// Snapshot image magic 'BNS3' and version
const SNAP_MAGIC: u32 = 0x33534E42;
const SNAP_VERSION: u32 = 12; // body motion lock removal

const SNAP_FLAG_VALIDATION: u32 = 0x1;
const SNAP_FLAG_DOUBLE_PRECISION: u32 = 0x2;

const build_double = @hasDecl(c, "BOX3D_DOUBLE_PRECISION");

/// Layout hash over all POD-copied structs + key constants.
/// Changing a struct size updates this, catching ABI drift early.
fn computeLayoutHash() u32 {
    const mixed = [_]u64{
        @sizeOf(c.b3Body),          @sizeOf(c.b3BodySim),
        @sizeOf(c.b3BodyState),     @sizeOf(c.b3Shape),
        @sizeOf(c.b3Contact),       @sizeOf(c.b3Manifold),
        @sizeOf(c.b3Joint),         @sizeOf(c.b3JointSim),
        @sizeOf(c.b3Island),        @sizeOf(c.b3IslandSim),
        @sizeOf(c.b3ContactLink),   @sizeOf(c.b3JointLink),
        @sizeOf(c.b3Sensor),        @sizeOf(c.b3Visitor),
        @sizeOf(c.b3SolverSet),     @sizeOf(c.b3GraphColor),
        @sizeOf(c.b3DynamicTree),   @sizeOf(c.b3TreeNode),
        @sizeOf(c.b3TreeProxy),     @sizeOf(c.b3HullData),
        @sizeOf(c.b3HullVertex),    @sizeOf(c.b3HullHalfEdge),
        @sizeOf(c.b3HullFace),      @sizeOf(c.b3Plane),
        @sizeOf(c.b3MeshData),      @sizeOf(MeshNodeLayout),
        @sizeOf(c.b3MeshTriangle),  @sizeOf(c.b3HeightFieldData),
        @sizeOf(c.b3CompoundData),  @sizeOf(c.b3CompoundCapsule),
        @sizeOf(c.b3CompoundSphere),
        c.B3_HULL_VERSION & 0xFFFFFFFF,
        c.B3_HULL_VERSION >> 32,
        c.B3_MESH_VERSION & 0xFFFFFFFF,
        c.B3_MESH_VERSION >> 32,
        c.B3_HEIGHT_FIELD_VERSION & 0xFFFFFFFF,
        c.B3_HEIGHT_FIELD_VERSION >> 32,
        c.B3_COMPOUND_VERSION & 0xFFFFFFFF,
        c.B3_COMPOUND_VERSION >> 32,
        @sizeOf(c.b3SetItem),       @sizeOf(c.b3IdPool),
        @sizeOf(c.b3SurfaceMaterial), @sizeOf(c.b3ContactSpec),
        @sizeOf(c.b3TriangleCache), c.B3_GRAPH_COLOR_COUNT,
        c.b3_bodyTypeCount,         @sizeOf(*anyopaque),
    };
    var h: u32 = 2166136261;
    for (mixed) |x| {
        h ^= @truncate(x);
        h *%= 16777619;
    }
    return h;
}

/// b3MeshNode's layout. Its bitfield union leaves the translated type opaque, so
/// sizeof comes from this mirror: lowerBound, the one u32 bitfield word, upperBound, triangleOffset.
const MeshNodeLayout = extern struct { lowerBound: c.b3Vec3, data: u32, upperBound: c.b3Vec3, triangleOffset: u32 };

const SnapHeader = extern struct {
    magic: u32,
    version: u32,
    layoutHash: u32,
    flags: u32,
};

/// Bounds-checked read cursor
const SnapReader = struct {
    data: [*]const u8,
    cursor: c_int,
    size: c_int,
    ok: bool,

    fn check(r: *SnapReader, need: c_int) void {
        if (need < 0 or @as(i64, r.cursor) + @as(i64, need) > @as(i64, r.size)) {
            r.ok = false;
        }
    }

    fn bytes(r: *SnapReader, dst: *anyopaque, n: c_int) void {
        r.check(n);
        if (!r.ok or n == 0) return;
        const at: usize = @intCast(r.cursor);
        const len: usize = @intCast(n);
        @memcpy(@as([*]u8, @ptrCast(dst))[0..len], r.data[at .. at + len]);
        r.cursor += n;
    }

    fn i32_(r: *SnapReader) c_int {
        var v: i32 = 0;
        r.bytes(&v, 4);
        return v;
    }

    fn u32_(r: *SnapReader) u32 {
        var v: u32 = 0;
        r.bytes(&v, 4);
        return v;
    }

    /// Bounds check before allocating from image
    fn checkCount(r: *const SnapReader, count: c_int, memSize: c_int, minStreamBytes: c_int) bool {
        if (count < 0 or memSize < 0 or minStreamBytes < 0) return false;
        if (memSize > 0 and count > @divTrunc(0x7FFFFFFF, memSize)) return false;
        const remaining = @as(i64, r.size) - @as(i64, r.cursor);
        return @as(i64, count) * @as(i64, minStreamBytes) <= remaining;
    }
};

fn writeI32(buf: *c.b3RecBuffer, v: c_int) void {
    const w: i32 = v;
    c.b3RecBufAppend(buf, &w, 4);
}

fn writeU32(buf: *c.b3RecBuffer, v: u32) void {
    c.b3RecBufAppend(buf, &v, 4);
}

fn writeBytes(buf: *c.b3RecBuffer, src: ?*const anyopaque, n: c_int) void {
    c.b3RecBufAppend(buf, src, n);
}

/// A value's raw bytes, padding included, as the C's sizeof writes.
fn writeValue(buf: *c.b3RecBuffer, v: anytype) void {
    writeBytes(buf, v, @sizeOf(@TypeOf(v.*)));
}

fn readValue(r: *SnapReader, v: anytype) void {
    r.bytes(v, @sizeOf(@TypeOf(v.*)));
}

/// sizeof(T) as the C's (int)sizeof
fn sizeOfInt(comptime T: type) c_int {
    return @sizeOf(T);
}

/// A C int byte count as the size_t b3Alloc / b3Free take.
fn usz(n: c_int) usize {
    return @intCast(n);
}

/// A b3Array's live elements. Empty for count 0, whose data may be NULL, which Zig will not slice.
fn items(a: anytype) []std.meta.Child(@FieldType(@TypeOf(a.*), "data")) {
    if (a.count == 0) return &.{};
    return a.data[0..usz(a.count)];
}

/// b3SerPodArray: count + raw bytes
fn serPodArray(buf: *c.b3RecBuffer, arr: anytype) void {
    const T = std.meta.Child(@FieldType(@TypeOf(arr.*), "data"));
    writeI32(buf, arr.count);
    if (arr.count > 0) {
        writeBytes(buf, arr.data, arr.count * sizeOfInt(T));
    }
}

/// b3DesPodArray
fn desPodArray(r: *SnapReader, arr: anytype) void {
    const T = std.meta.Child(@FieldType(@TypeOf(arr.*), "data"));
    const cnt = r.i32_();
    const elemSize = sizeOfInt(T);
    if (r.ok and r.checkCount(cnt, elemSize, elemSize) == false) {
        r.ok = false;
    }
    if (r.ok and cnt > 0) {
        array.resize(arr, cnt);
        r.bytes(@ptrCast(arr.data), cnt * elemSize);
    } else if (r.ok) {
        arr.count = 0;
    }
}

/// Id pool: nextIndex + freeArray
fn serIdPool(buf: *c.b3RecBuffer, pool: *const c.b3IdPool) void {
    writeI32(buf, pool.nextIndex);
    serPodArray(buf, &pool.freeArray);
}

fn desIdPool(r: *SnapReader, pool: *c.b3IdPool) void {
    pool.nextIndex = r.i32_();
    desPodArray(r, &pool.freeArray);
}

/// BitSet: blockCount + raw words
fn serBitSet(buf: *c.b3RecBuffer, bs: *const c.b3BitSet) void {
    writeU32(buf, bs.blockCount);
    if (bs.blockCount > 0) {
        writeBytes(buf, bs.bits, @intCast(@as(usize, bs.blockCount) * @sizeOf(u64)));
    }
}

fn desBitSet(r: *SnapReader, bs: *c.b3BitSet) void {
    const blockCount = r.u32_();
    if (r.ok and r.checkCount(@bitCast(blockCount), @sizeOf(u64), @sizeOf(u64)) == false) {
        r.ok = false;
    }
    c.b3DestroyBitSet(bs);
    if (!r.ok) return;
    const blockCapacity: u32 = if (blockCount > 0) blockCount else 1;
    const bits: [*c]u64 = @ptrCast(@alignCast(c.b3Alloc(@as(usize, blockCapacity) * @sizeOf(u64))));
    @memset(bits[0..blockCapacity], 0);
    bs.bits = bits;
    bs.blockCapacity = blockCapacity;
    bs.blockCount = blockCount;
    if (blockCount > 0) {
        r.bytes(bits, @intCast(@as(usize, blockCount) * @sizeOf(u64)));
    }
}

/// HashSet: capacity + count + raw items (probe order depends on layout)
fn serHashSet(buf: *c.b3RecBuffer, hs: *const c.b3HashSet) void {
    writeU32(buf, hs.capacity);
    writeU32(buf, hs.count);
    if (hs.capacity > 0) {
        writeBytes(buf, hs.items, @intCast(@as(usize, hs.capacity) * @sizeOf(c.b3SetItem)));
    }
}

fn desHashSet(r: *SnapReader, hs: *c.b3HashSet) void {
    const cap = r.u32_();
    const cnt = r.u32_();
    const valid = r.checkCount(@bitCast(cap), @sizeOf(c.b3SetItem), @sizeOf(c.b3SetItem)) and
        (cap & (cap -% 1)) == 0 and cnt <= cap;
    if (r.ok and valid == false and (cap != 0 or cnt != 0)) {
        r.ok = false;
    }
    c.b3DestroySet(hs);
    if (!r.ok) return;
    if (cap > 0) {
        hs.items = @ptrCast(@alignCast(c.b3Alloc(@as(usize, cap) * @sizeOf(c.b3SetItem))));
        hs.capacity = cap;
        hs.count = cnt;
        r.bytes(@ptrCast(hs.items), @intCast(@as(usize, cap) * @sizeOf(c.b3SetItem)));
    } else {
        hs.items = null;
        hs.capacity = 0;
        hs.count = 0;
    }
}

/// DynamicTree: version, scalars, then nodes and parents to nodeEnd and proxies at capacity.
/// The empty node and the free pairs are sentinels below the end and travel as they are. Only the
/// stale tail above the end, the spare array and the rebuild scratch are skipped.
fn serTree(buf: *c.b3RecBuffer, tree: *const c.b3DynamicTree) void {
    writeBytes(buf, &tree.version, @sizeOf(u64));
    writeI32(buf, tree.nodeEnd);
    writeI32(buf, tree.pairFreeList);
    writeI32(buf, tree.proxyCount);
    writeI32(buf, tree.proxyCapacity);
    writeI32(buf, tree.proxyFreeList);
    writeI32(buf, if (tree.dfsOrdered) 1 else 0);
    if (tree.nodeEnd > 0) {
        writeBytes(buf, tree.nodes, tree.nodeEnd * sizeOfInt(c.b3TreeNode));
        writeBytes(buf, tree.parents, tree.nodeEnd * sizeOfInt(i32));
    }
    if (tree.proxyCapacity > 0) {
        writeBytes(buf, tree.proxies, tree.proxyCapacity * sizeOfInt(c.b3TreeProxy));
    }
}

fn desTree(r: *SnapReader, tree: *c.b3DynamicTree) void {
    var version: u64 = 0;
    r.bytes(&version, @sizeOf(u64));
    const nodeEnd = r.i32_();
    const pairFreeList = r.i32_();
    const proxyCount = r.i32_();
    const proxyCapacity = r.i32_();
    const proxyFreeList = r.i32_();
    const dfsOrdered = r.i32_() != 0;

    if (r.ok and r.checkCount(nodeEnd, sizeOfInt(c.b3TreeNode), sizeOfInt(c.b3TreeNode)) == false) {
        r.ok = false;
    }

    if (r.ok and r.checkCount(proxyCapacity, sizeOfInt(c.b3TreeProxy), sizeOfInt(c.b3TreeProxy)) == false) {
        r.ok = false;
    }

    if (r.ok and (nodeEnd < 2 or (nodeEnd & 1) != 0 or proxyCapacity < 1)) {
        r.ok = false;
    }

    // Free existing allocation including the spare array and any rebuild scratch
    c.b3Free(tree.nodes, usz(tree.nodeCapacity * sizeOfInt(c.b3TreeNode)));
    c.b3Free(tree.parents, usz(tree.nodeCapacity * sizeOfInt(i32)));
    c.b3Free(tree.proxies, usz(tree.proxyCapacity * sizeOfInt(c.b3TreeProxy)));
    c.b3Free(tree.swapNodes, usz(tree.nodeCapacity * sizeOfInt(c.b3TreeNode)));
    c.b3Free(tree.leafIndices, usz(tree.rebuildCapacity * sizeOfInt(c_int)));
    c.b3Free(tree.leafNodes, usz(tree.rebuildCapacity * sizeOfInt(c.b3TreeNode)));
    c.b3Free(tree.leafBoxes, usz(tree.rebuildCapacity * sizeOfInt(c.b3AABB)));
    c.b3Free(tree.leafCenters, usz(tree.rebuildCapacity * sizeOfInt(c.b3Vec3)));
    c.b3Free(tree.binIndices, usz(tree.rebuildCapacity * sizeOfInt(c_int)));
    tree.nodes = null;
    tree.parents = null;
    tree.proxies = null;
    tree.swapNodes = null;
    tree.leafIndices = null;
    tree.leafNodes = null;
    tree.leafBoxes = null;
    tree.leafCenters = null;
    tree.binIndices = null;
    tree.nodeEnd = 0;
    tree.nodeCapacity = 0;
    tree.proxyCapacity = 0;
    tree.rebuildCapacity = 0;

    if (!r.ok) return;

    tree.version = version;
    tree.nodeEnd = nodeEnd;
    tree.nodeCapacity = nodeEnd;
    tree.pairFreeList = pairFreeList;
    tree.proxyCount = proxyCount;
    tree.proxyCapacity = proxyCapacity;
    tree.proxyFreeList = proxyFreeList;
    tree.dfsOrdered = dfsOrdered;

    tree.nodes = @ptrCast(@alignCast(c.b3Alloc(usz(nodeEnd * sizeOfInt(c.b3TreeNode)))));
    tree.parents = @ptrCast(@alignCast(c.b3Alloc(usz(nodeEnd * sizeOfInt(i32)))));
    r.bytes(@ptrCast(tree.nodes), nodeEnd * sizeOfInt(c.b3TreeNode));
    r.bytes(@ptrCast(tree.parents), nodeEnd * sizeOfInt(i32));

    tree.proxies = @ptrCast(@alignCast(c.b3Alloc(usz(proxyCapacity * sizeOfInt(c.b3TreeProxy)))));
    r.bytes(@ptrCast(tree.proxies), proxyCapacity * sizeOfInt(c.b3TreeProxy));
}

/// Solver set: setIndex + 5 arrays (note: contactIndices is int array, not contactSims)
fn serSolverSet(buf: *c.b3RecBuffer, set: *const c.b3SolverSet) void {
    writeI32(buf, set.setIndex);
    serPodArray(buf, &set.bodySims);
    serPodArray(buf, &set.bodyStates);
    serPodArray(buf, &set.jointSims);
    serPodArray(buf, &set.contactIndices);
    serPodArray(buf, &set.islandSims);
}

fn desSolverSet(r: *SnapReader, set: *c.b3SolverSet) void {
    set.setIndex = r.i32_();
    desPodArray(r, &set.bodySims);
    desPodArray(r, &set.bodyStates);
    desPodArray(r, &set.jointSims);
    desPodArray(r, &set.contactIndices);
    desPodArray(r, &set.islandSims);
}

fn serNames(buf: *c.b3RecBuffer, cache: *const c.b3NameCache) void {
    writeI32(buf, cache.entries.count);
    for (items(&cache.entries)) |*entry| {
        writeU32(buf, entry.hash);
        writeI32(buf, entry.length);
        c.b3RecBufAppend(buf, entry.name, entry.length);
    }
}

fn desNames(r: *SnapReader, cache: *c.b3NameCache) void {
    const count = r.i32_();

    if (r.ok and r.checkCount(count, @sizeOf(c.b3NameEntry), 8) == false) {
        r.ok = false;
    }

    if (r.ok == false) return;

    array.reserve(&cache.entries, count);
    var i: c_int = 0;
    while (i < count) : (i += 1) {
        const hash = r.u32_();
        const length = r.i32_();
        if (r.ok == false or length < 0 or length > r.size - r.cursor) {
            r.ok = false;
            return;
        }
        const name: [*c]u8 = @ptrCast(c.b3Alloc(usz(length + 1)));
        r.bytes(name, length);
        name[usz(length)] = 0;
        c.b3LoadName(cache, hash, name, length);
    }
}

/// Graph color: bodySet (non-overflow only) + jointSims + convexContacts + contacts
fn serGraphColor(buf: *c.b3RecBuffer, color: *const c.b3GraphColor, isOverflow: bool) void {
    if (!isOverflow) {
        serBitSet(buf, &color.bodySet);
    }
    serPodArray(buf, &color.jointSims);
    serPodArray(buf, &color.convexContacts);
    serPodArray(buf, &color.contacts);
    // wideConstraints / manifoldConstraints / contactConstraints are transient, not serialized
}

fn desGraphColor(r: *SnapReader, color: *c.b3GraphColor, isOverflow: bool) void {
    if (!isOverflow) {
        desBitSet(r, &color.bodySet);
    }
    desPodArray(r, &color.jointSims);
    desPodArray(r, &color.convexContacts);
    desPodArray(r, &color.contacts);
    // Transient pointers left at NULL/0 from shell
}

/// World simulation scalars (never host/callback/worker state)
fn serWorldConfig(buf: *c.b3RecBuffer, world: *const c.b3World) void {
    writeValue(buf, &world.gravity);
    writeValue(buf, &world.hitEventThreshold);
    writeValue(buf, &world.restitutionThreshold);
    writeI32(buf, world.restitutionIterations);
    writeValue(buf, &world.maxLinearSpeed);
    writeValue(buf, &world.isotropicInertiaTolerance);
    writeValue(buf, &world.contactSpeed);
    writeValue(buf, &world.contactHertz);
    writeValue(buf, &world.contactDampingRatio);
    writeValue(buf, &world.contactRecycleDistance);
    writeValue(buf, &world.stepIndex);
    writeI32(buf, world.splitIslandId);
    writeValue(buf, &world.inv_h);
    writeValue(buf, &world.inv_dt);
    writeI32(buf, world.endEventArrayIndex);
    writeI32(buf, world.compoundShapeCount);
    writeValue(buf, &world.maxCapacity);
    var flags: u8 = 0;
    flags |= if (world.enableSleep) 0x01 else 0;
    flags |= if (world.enableWarmStarting) 0x02 else 0;
    flags |= if (world.enableContinuous) 0x04 else 0;
    flags |= if (world.enableSpeculative) 0x08 else 0;
    flags |= if (world.enableRestitutionPropagation) 0x10 else 0;
    c.b3RecBufAppend(buf, &flags, 1);
}

fn desWorldConfig(r: *SnapReader, world: *c.b3World) void {
    readValue(r, &world.gravity);
    readValue(r, &world.hitEventThreshold);
    readValue(r, &world.restitutionThreshold);
    world.restitutionIterations = r.i32_();
    readValue(r, &world.maxLinearSpeed);
    readValue(r, &world.isotropicInertiaTolerance);
    readValue(r, &world.contactSpeed);
    readValue(r, &world.contactHertz);
    readValue(r, &world.contactDampingRatio);
    readValue(r, &world.contactRecycleDistance);
    readValue(r, &world.stepIndex);
    world.splitIslandId = r.i32_();
    readValue(r, &world.inv_h);
    readValue(r, &world.inv_dt);
    world.endEventArrayIndex = r.i32_();
    world.compoundShapeCount = r.i32_();
    readValue(r, &world.maxCapacity);
    var flags: u8 = 0;
    r.bytes(&flags, 1);
    world.enableSleep = (flags & 0x01) != 0;
    world.enableWarmStarting = (flags & 0x02) != 0;
    world.enableContinuous = (flags & 0x04) != 0;
    world.enableSpeculative = (flags & 0x08) != 0;
    world.enableRestitutionPropagation = (flags & 0x10) != 0;
}

/// The C's struct copy: every byte, padding included, since the image is raw bytes.
fn rawCopy(dst: anytype, src: *const @TypeOf(dst.*)) void {
    @memcpy(std.mem.asBytes(dst), std.mem.asBytes(src));
}

/// Shapes carry pointer fields: materials, userData, userShape, and the geometry union.
/// Serialize the POD scalars with pointers nulled, then the owned materials array, then geometry.
/// A single material lives inline in the struct image.
/// Hull/mesh/heightField/compound are interned into the recording registry; sphere/capsule inline.
fn serShapes(buf: *c.b3RecBuffer, world: *c.b3World, rec: *c.b3Recording) void {
    const count = world.shapes.count;
    writeI32(buf, count);

    for (items(&world.shapes), 0..) |*src, i| {
        var shape: c.b3Shape = undefined;
        rawCopy(&shape, src);
        const isLive = shape.id == i;

        // Null out pointer fields before writing the raw struct
        shape.materials = null;
        shape.userData = null;
        shape.userShape = null;
        // Zero the geometry union so free-slot images have deterministic bytes
        if (!isLive) {
            @memset(std.mem.asBytes(&shape.unnamed_0.capsule), 0);
        }
        writeValue(buf, &shape);

        if (!isLive) {
            // Free slot: no materials or geometry
            writeI32(buf, 0); // materialCount
            writeI32(buf, -1); // geometry kind sentinel
            continue;
        }

        // Owned material array. Only multi material meshes and compounds have one. A single material
        // already rode along inline in the struct image, so write a zero length for it.
        if (src.materials != null) {
            writeI32(buf, src.materialCount);
            writeBytes(buf, src.materials, src.materialCount * sizeOfInt(c.b3SurfaceMaterial));
        } else {
            writeI32(buf, 0);
        }

        // Geometry
        switch (src.type) {
            c.b3_sphereShape => {
                writeI32(buf, c.b3_sphereShape);
                writeValue(buf, &src.unnamed_0.sphere);
            },
            c.b3_capsuleShape => {
                writeI32(buf, c.b3_capsuleShape);
                writeValue(buf, &src.unnamed_0.capsule);
            },
            c.b3_hullShape => {
                writeI32(buf, c.b3_hullShape);
                writeU32(buf, c.b3RecInternHull(rec, src.unnamed_0.hull));
            },
            c.b3_meshShape => {
                writeI32(buf, c.b3_meshShape);
                writeU32(buf, c.b3RecInternMesh(rec, src.unnamed_0.mesh.data));
                writeValue(buf, &src.unnamed_0.mesh.scale);
            },
            c.b3_heightShape => {
                writeI32(buf, c.b3_heightShape);
                writeU32(buf, c.b3RecInternHeightField(rec, src.unnamed_0.heightField));
            },
            c.b3_compoundShape => {
                writeI32(buf, c.b3_compoundShape);
                writeU32(buf, c.b3RecInternCompound(rec, src.unnamed_0.compound));
            },
            else => {
                // A live shape must have a known geometry type. Fail loudly rather than emit a shape
                // with no geometry that would silently lose its collision on restore.
                base.assert(false);
                writeI32(buf, -1);
            },
        }
    }
}

/// The registry slot's bytes for geometry id `gid`, or null on a corrupt image.
fn geometrySlot(r: *SnapReader, rdr: *c.b3RecReader, gid: u32, kind: c.b3GeometryKind) ?[*]u8 {
    const slot: ?*c.b3RegistrySlot = c.b3RecGetSlot(rdr, gid, kind);
    if (slot == null) {
        r.ok = false;
        return null;
    }
    return slot.?.bytes;
}

fn desShapes(r: *SnapReader, world: *c.b3World, rdr: *c.b3RecReader) void {
    const count = r.i32_();
    if (r.ok and r.checkCount(count, sizeOfInt(c.b3Shape), sizeOfInt(c.b3Shape)) == false) {
        r.ok = false;
    }
    if (!r.ok) return;

    // Save renderer handles before the array is wiped. A keyframe restore is a deterministic replay
    // state, so a live shape that still occupies the same slot with the same generation is the same
    // shape with the same geometry. Carrying its handle over avoids tearing down and rebuilding every
    // GPU mesh on each seek, which the host (a 3D renderer) would otherwise pay for. Handles that are
    // not reclaimed below belong to shapes that are gone or were replaced, and get released so the host
    // pool does not leak across seeks.
    const oldShapeCount: usize = @intCast(world.shapes.count);
    var savedUserShape: ?[*]?*anyopaque = null;
    var savedGeneration: [*c]u16 = null;
    if (oldShapeCount > 0) {
        const saved: [*c]?*anyopaque = @ptrCast(@alignCast(c.b3Alloc(oldShapeCount * @sizeOf(?*anyopaque))));
        savedGeneration = @ptrCast(@alignCast(c.b3Alloc(oldShapeCount * @sizeOf(u16))));
        for (items(&world.shapes), 0..) |*old, i| {
            const oldLive = old.id == i;
            saved[i] = if (oldLive) old.userShape else null;
            savedGeneration[i] = old.generation;
        }
        savedUserShape = saved;
    }

    array.resize(&world.shapes, count);
    if (count > 0) {
        @memset(std.mem.sliceAsBytes(world.shapes.data[0..usz(count)]), 0);
    }

    for (items(&world.shapes), 0..) |*dst, i| {
        if (!r.ok) break;
        readValue(r, dst);
        // Pointer fields were written as NULL; set them cleanly
        dst.materials = null;
        dst.userData = null;
        dst.userShape = null;
        @memset(std.mem.asBytes(&dst.unnamed_0.capsule), 0);

        const isLive = dst.id == i;

        // Carry the renderer handle over when the same shape still occupies this slot. Consumed
        // handles are nulled so the teardown sweep only releases the ones that vanished.
        if (savedUserShape) |saved| {
            if (isLive and i < oldShapeCount and saved[i] != null and savedGeneration[i] == dst.generation) {
                dst.userShape = saved[i];
                saved[i] = null;
            }
        }

        // Serializer writes: matCount, matData, geoKind, geoData
        const matCount = r.i32_();

        if (!r.ok) break;

        if (!isLive) {
            // Free slot: matCount=0, geoKind=-1
            _ = r.i32_(); // consume the geoKind sentinel
            continue;
        }

        // Owned material array (written before geoKind in serializer). A zero length means the single
        // material is already inline in the restored struct image, so leave materialCount as restored.
        if (matCount > 0) {
            if (r.checkCount(matCount, sizeOfInt(c.b3SurfaceMaterial), sizeOfInt(c.b3SurfaceMaterial)) == false) {
                r.ok = false;
                break;
            }
            dst.materialCount = matCount;
            dst.materials = @ptrCast(@alignCast(c.b3Alloc(usz(matCount) * @sizeOf(c.b3SurfaceMaterial))));
            r.bytes(@ptrCast(dst.materials), matCount * sizeOfInt(c.b3SurfaceMaterial));
        } else {
            dst.materials = null;
        }

        const geoKind = r.i32_();

        // Geometry
        switch (@as(c.b3ShapeType, @bitCast(geoKind))) {
            c.b3_sphereShape => readValue(r, &dst.unnamed_0.sphere),
            c.b3_capsuleShape => readValue(r, &dst.unnamed_0.capsule),
            c.b3_hullShape => {
                const gid = r.u32_();
                // The switch ends the loop body, so `continue` is the C's switch break.
                if (!r.ok) continue;
                const bytes = geometrySlot(r, rdr, gid, c.b3_geometryHull) orelse continue;
                // Hull is cloned into the world DB; pass raw bytes directly
                dst.unnamed_0.hull = c.b3AddHullToDatabase(world, @ptrCast(@alignCast(bytes)));
            },
            c.b3_meshShape => {
                const gid = r.u32_();
                var scale: c.b3Vec3 = undefined;
                readValue(r, &scale);
                if (!r.ok) continue;
                const bytes = geometrySlot(r, rdr, gid, c.b3_geometryMesh) orelse continue;
                // Mesh is a self-contained blob used by reference; point straight at the pristine bytes.
                dst.unnamed_0.mesh.data = @ptrCast(@alignCast(bytes));
                dst.unnamed_0.mesh.scale = scale;
            },
            c.b3_heightShape => {
                const gid = r.u32_();
                if (!r.ok) continue;
                const bytes = geometrySlot(r, rdr, gid, c.b3_geometryHeightField) orelse continue;
                // Self-contained blob used by reference; point straight at the pristine bytes.
                dst.unnamed_0.heightField = @ptrCast(@alignCast(bytes));
            },
            c.b3_compoundShape => {
                const gid = r.u32_();
                if (!r.ok) continue;
                const bytes = geometrySlot(r, rdr, gid, c.b3_geometryCompound) orelse continue;
                dst.unnamed_0.compound = @ptrCast(@alignCast(bytes));
            },
            else => {
                // Unknown geometry kind means a corrupt or unsupported snapshot. Fail the load instead
                // of leaving a shape with no geometry.
                r.ok = false;
            },
        }
    }

    // Release handles for shapes that are gone or were replaced this restore, so the host pool and any
    // GPU resources they pinned do not leak across seeks.
    if (savedUserShape) |saved| {
        for (saved[0..oldShapeCount]) |handle| {
            if (handle != null and world.destroyDebugShape != null) {
                world.destroyDebugShape.?(handle, world.userDebugShapeContext);
            }
        }
        c.b3Free(@ptrCast(saved), oldShapeCount * @sizeOf(?*anyopaque));
        c.b3Free(savedGeneration, oldShapeCount * @sizeOf(u16));
    }
}

const sim_mesh_contact: u32 = c.b3_simMeshContact;

/// Contact serialization. b3Contact is not fully POD:
/// - manifolds: heap array of b3Manifold, allocated via b3AllocateManifolds
/// - meshContact.triangleCache: heap b3Array, active when b3_simMeshContact flag is set
/// Serialize: raw struct (with nulled manifolds/triangleCache), then manifolds, then triangleCache.
fn serContacts(buf: *c.b3RecBuffer, world: *c.b3World) void {
    const count = world.contacts.count;
    writeI32(buf, count);

    for (items(&world.contacts), 0..) |*contact, i| {
        const isLive = contact.contactId == i;

        // Write raw struct with pointer fields zeroed
        var copy: c.b3Contact = undefined;
        rawCopy(&copy, contact);
        copy.manifolds = null;
        if (copy.flags & sim_mesh_contact != 0) {
            copy.unnamed_0.meshContact.triangleCache.data = null;
            copy.unnamed_0.meshContact.triangleCache.count = 0;
            copy.unnamed_0.meshContact.triangleCache.capacity = 0;
        }
        writeValue(buf, &copy);

        if (!isLive) {
            // Free slot: no heap data
            writeI32(buf, 0); // manifoldCount
            // No triangleCache
            continue;
        }

        // Manifolds
        writeI32(buf, contact.manifoldCount);
        if (contact.manifoldCount > 0 and contact.manifolds != null) {
            writeBytes(buf, contact.manifolds, contact.manifoldCount * sizeOfInt(c.b3Manifold));
        }

        // Mesh triangleCache
        if (contact.flags & sim_mesh_contact != 0) {
            const cache = &contact.unnamed_0.meshContact.triangleCache;
            writeI32(buf, cache.count);
            if (cache.count > 0) {
                writeBytes(buf, cache.data, cache.count * sizeOfInt(c.b3TriangleCache));
            }
        }
    }
}

fn desContacts(r: *SnapReader, world: *c.b3World) void {
    const count = r.i32_();
    if (r.ok and r.checkCount(count, sizeOfInt(c.b3Contact), sizeOfInt(c.b3Contact)) == false) {
        r.ok = false;
    }
    if (!r.ok) return;

    array.resize(&world.contacts, count);
    if (count > 0) {
        @memset(std.mem.sliceAsBytes(world.contacts.data[0..usz(count)]), 0);
    }

    for (items(&world.contacts), 0..) |*dst, i| {
        if (!r.ok) break;
        readValue(r, dst);
        dst.manifolds = null;
        const cache = &dst.unnamed_0.meshContact.triangleCache;
        if (dst.flags & sim_mesh_contact != 0) {
            cache.data = null;
            cache.count = 0;
            cache.capacity = 0;
        }

        const isLive = dst.contactId == i;

        const manifoldCount = r.i32_();

        if (!r.ok) break;

        if (isLive and manifoldCount > 0) {
            if (manifoldCount > c.B3_MAX_MANIFOLDS or
                r.checkCount(manifoldCount, sizeOfInt(c.b3Manifold), sizeOfInt(c.b3Manifold)) == false)
            {
                r.ok = false;
                break;
            }
            dst.manifolds = c.b3AllocateManifolds(world, manifoldCount);
            dst.manifoldCount = manifoldCount;
            r.bytes(@ptrCast(dst.manifolds), manifoldCount * sizeOfInt(c.b3Manifold));
        } else {
            dst.manifolds = null;
            dst.manifoldCount = 0;
        }

        // Mesh triangleCache
        if (isLive and (dst.flags & sim_mesh_contact != 0)) {
            const cacheCount = r.i32_();
            if (!r.ok) break;
            if (cacheCount > 0) {
                if (r.checkCount(cacheCount, sizeOfInt(c.b3TriangleCache), sizeOfInt(c.b3TriangleCache)) == false) {
                    r.ok = false;
                    break;
                }
                array.resize(cache, cacheCount);
                r.bytes(@ptrCast(cache.data), cacheCount * sizeOfInt(c.b3TriangleCache));
            }
        }
    }
}

/// Free per-object heap that b3DeserializeIntoShell will overwrite,
/// so restoring over a populated world doesn't leak.
fn freeLiveSimElements(world: *c.b3World) void {
    // Shape heap: materials and hull DB references
    for (items(&world.shapes), 0..) |*s, i| {
        if (s.id != i) continue;
        // A single material lives inline (materials == NULL). Multi material meshes and compounds own
        // the array, so free it exactly as b3DestroyShapeAllocations does.
        if (s.materials != null) {
            c.b3Free(s.materials, usz(s.materialCount) * @sizeOf(c.b3SurfaceMaterial));
            s.materials = null;
            s.materialCount = 0;
        }
        // Hull is ref-counted in the world DB; release before overwrite so re-adding is ref-neutral.
        if (s.type == c.b3_hullShape and s.unnamed_0.hull != null) {
            c.b3RemoveHullFromDatabase(world, s.unnamed_0.hull);
            s.unnamed_0.hull = null;
        }
        // name / userData / userShape are host-owned; do not free
    }

    // Contact heap: manifolds + mesh triangleCache
    for (items(&world.contacts), 0..) |*contact, i| {
        if (contact.contactId == i) {
            if (contact.manifolds != null) {
                c.b3FreeManifolds(world, contact.manifolds, contact.manifoldCount);
                contact.manifolds = null;
                contact.manifoldCount = 0;
            }
            if (contact.flags & sim_mesh_contact != 0) {
                array.destroy(&contact.unnamed_0.meshContact.triangleCache);
            }
        }
    }

    // Sensor heap: inner arrays
    for (items(&world.sensors)) |*sensor| {
        array.destroy(&sensor.hits);
        array.destroy(&sensor.overlaps1);
        array.destroy(&sensor.overlaps2);
    }

    // Island heap: inner arrays
    for (items(&world.islands)) |*island| {
        array.destroy(&island.bodies);
        array.destroy(&island.contacts);
        array.destroy(&island.joints);
    }
}

pub export fn b3SerializeWorld(world: *c.b3World, buf: *c.b3RecBuffer, rec: *c.b3Recording) c_int {
    const startSize = buf.size;

    // Snapshot header
    var hdr: SnapHeader = .{
        .magic = SNAP_MAGIC,
        .version = SNAP_VERSION,
        .layoutHash = computeLayoutHash(),
        .flags = if (c.B3_ENABLE_VALIDATION != 0) SNAP_FLAG_VALIDATION else 0,
    };
    if (build_double) hdr.flags |= SNAP_FLAG_DOUBLE_PRECISION;
    writeValue(buf, &hdr);

    // World scalars
    serWorldConfig(buf, world);

    // 6 id pools (Box3D has no chainIdPool)
    serIdPool(buf, &world.bodyIdPool);
    serIdPool(buf, &world.shapeIdPool);
    serIdPool(buf, &world.contactIdPool);
    serIdPool(buf, &world.jointIdPool);
    serIdPool(buf, &world.islandIdPool);
    serIdPool(buf, &world.solverSetIdPool);

    // Solver sets
    const setCount = c.b3GetSolverSetCount(world);
    writeI32(buf, setCount);
    var i: c_int = 0;
    while (i < setCount) : (i += 1) {
        serSolverSet(buf, c.b3GetSolverSet(world, i));
    }

    // Sparse body array (userData is host wiring, zero it on the copy)
    writeI32(buf, world.bodies.count);
    for (items(&world.bodies)) |*body| {
        var elem: c.b3Body = undefined;
        rawCopy(&elem, body);
        elem.userData = null;
        writeValue(buf, &elem);
    }

    // Shape sparse array with geometry interning
    serShapes(buf, world, rec);

    serPodArray(buf, &world.fatAABBs);

    // Contact sparse array with manifold and mesh triangleCache
    serContacts(buf, world);

    // Joint sparse array (userData scrubbed)
    writeI32(buf, world.joints.count);
    for (items(&world.joints)) |*joint| {
        var elem: c.b3Joint = undefined;
        rawCopy(&elem, joint);
        elem.userData = null;
        writeValue(buf, &elem);
    }

    // Sensors: shapeId + 3 inner arrays each
    writeI32(buf, world.sensors.count);
    for (items(&world.sensors)) |*s| {
        writeI32(buf, s.shapeId);
        serPodArray(buf, &s.hits);
        serPodArray(buf, &s.overlaps1);
        serPodArray(buf, &s.overlaps2);
    }

    // Islands: 4 scalars + 3 inner arrays each
    writeI32(buf, world.islands.count);
    for (items(&world.islands)) |*island| {
        writeI32(buf, island.setIndex);
        writeI32(buf, island.localIndex);
        writeI32(buf, island.islandId);
        writeI32(buf, island.constraintRemoveCount);
        serPodArray(buf, &island.bodies);
        serPodArray(buf, &island.contacts);
        serPodArray(buf, &island.joints);
    }

    // Broad phase
    const bp = &world.broadPhase;
    for (bp.trees[0..c.b3_bodyTypeCount]) |*tree| {
        serTree(buf, tree);
    }
    serHashSet(buf, &bp.pairSet);

    // Constraint graph
    for (&world.constraintGraph.colors, 0..) |*color, k| {
        serGraphColor(buf, color, k == c.B3_OVERFLOW_INDEX);
    }

    serNames(buf, &world.names);

    return buf.size - startSize;
}

pub export fn b3DeserializeIntoShell(data: [*c]const u8, size: c_int, world: *c.b3World, rdr: *c.b3RecReader) bool {
    if (data == null or size < @sizeOf(SnapHeader)) return false;

    // Validate header
    var hdr: SnapHeader = undefined;
    @memcpy(std.mem.asBytes(&hdr), data[0..@sizeOf(SnapHeader)]);
    if (hdr.magic != SNAP_MAGIC or hdr.version != SNAP_VERSION) {
        _ = c.printf("b3DeserializeIntoShell: bad magic/version\n");
        return false;
    }
    const imageDouble = (hdr.flags & SNAP_FLAG_DOUBLE_PRECISION) != 0;
    if (imageDouble != build_double) {
        _ = c.printf("b3DeserializeIntoShell: precision mismatch\n");
        return false;
    }
    if (hdr.layoutHash != computeLayoutHash()) {
        _ = c.printf("b3DeserializeIntoShell: layout hash mismatch\n");
        return false;
    }

    var reader: SnapReader = .{ .data = data, .cursor = @sizeOf(SnapHeader), .size = size, .ok = true };
    const r = &reader;

    // Free existing per-object heap before overwriting
    freeLiveSimElements(world);

    // 1. World scalars
    desWorldConfig(r, world);

    // 2. 6 id pools; destroy the pre-created sets' pool state first
    desIdPool(r, &world.bodyIdPool);
    desIdPool(r, &world.shapeIdPool);
    desIdPool(r, &world.contactIdPool);
    desIdPool(r, &world.jointIdPool);
    desIdPool(r, &world.islandIdPool);
    desIdPool(r, &world.solverSetIdPool);

    // 3. Solver sets: destroy inner arrays of existing sets first
    const oldSetCount = c.b3GetSolverSetCount(world);
    var i: c_int = 0;
    while (i < oldSetCount) : (i += 1) {
        const set = c.b3GetSolverSet(world, i);
        array.destroy(&set.*.bodySims);
        array.destroy(&set.*.bodyStates);
        array.destroy(&set.*.jointSims);
        array.destroy(&set.*.contactIndices);
        array.destroy(&set.*.islandSims);
    }

    const setCount = r.i32_();
    if (r.ok and (setCount < c.b3_firstSleepingSet or
        r.checkCount(setCount, sizeOfInt(c.b3SolverSet), 6 * sizeOfInt(c_int)) == false))
    {
        r.ok = false;
    }
    if (r.ok) {
        const sleepingSetCount = setCount - c.b3_firstSleepingSet;
        array.resize(&world.sleepingSets, sleepingSetCount);
        @memset(std.mem.asBytes(&world.fixedSets), 0);
        if (sleepingSetCount > 0) {
            @memset(std.mem.sliceAsBytes(world.sleepingSets.data[0..usz(sleepingSetCount)]), 0);
        }

        i = 0;
        while (i < setCount) : (i += 1) {
            desSolverSet(r, c.b3GetSolverSet(world, i));
        }
    }

    if (!r.ok) return false;

    // 4. Body sparse array
    {
        const bodyCount = r.i32_();
        if (r.ok and r.checkCount(bodyCount, sizeOfInt(c.b3Body), sizeOfInt(c.b3Body)) == false) {
            r.ok = false;
        }
        if (r.ok) {
            array.resize(&world.bodies, bodyCount);
            for (items(&world.bodies)) |*body| {
                readValue(r, body);
                body.userData = null;
                body.bodyMoveIndex = c.B3_NULL_INDEX;
            }
            array.clear(&world.bodyMoveEvents);
        }
    }

    if (!r.ok) return false;

    // 5. Shape sparse array
    desShapes(r, world, rdr);

    if (!r.ok) return false;

    desPodArray(r, &world.fatAABBs);

    if (!r.ok) return false;

    // 6. Contact sparse array
    desContacts(r, world);

    if (!r.ok) return false;

    // 7. Joint sparse array
    {
        const jointCount = r.i32_();
        if (r.ok and r.checkCount(jointCount, sizeOfInt(c.b3Joint), sizeOfInt(c.b3Joint)) == false) {
            r.ok = false;
        }
        if (r.ok) {
            array.resize(&world.joints, jointCount);
            for (items(&world.joints)) |*joint| {
                readValue(r, joint);
                joint.userData = null;
            }
        }
    }

    // 8. Sensors
    {
        array.destroy(&world.sensors);
        array.create(&world.sensors);

        const sensorCount = r.i32_();
        if (r.ok and r.checkCount(sensorCount, sizeOfInt(c.b3Sensor), 4 * sizeOfInt(c_int)) == false) {
            r.ok = false;
        }
        if (r.ok) {
            array.resize(&world.sensors, sensorCount);
            if (sensorCount > 0) {
                @memset(std.mem.sliceAsBytes(world.sensors.data[0..usz(sensorCount)]), 0);
            }
        }

        i = 0;
        while (i < sensorCount and r.ok) : (i += 1) {
            const s = &world.sensors.data[usz(i)];
            s.shapeId = r.i32_();
            array.create(&s.hits);
            array.create(&s.overlaps1);
            array.create(&s.overlaps2);
            desPodArray(r, &s.hits);
            desPodArray(r, &s.overlaps1);
            desPodArray(r, &s.overlaps2);
        }
    }

    // 9. Islands
    {
        array.destroy(&world.islands);
        array.create(&world.islands);

        const islandCount = r.i32_();
        if (r.ok and r.checkCount(islandCount, sizeOfInt(c.b3Island), 7 * sizeOfInt(c_int)) == false) {
            r.ok = false;
        }
        if (r.ok) {
            array.resize(&world.islands, islandCount);
            if (islandCount > 0) {
                @memset(std.mem.sliceAsBytes(world.islands.data[0..usz(islandCount)]), 0);
            }
        }

        i = 0;
        while (i < islandCount and r.ok) : (i += 1) {
            const island = &world.islands.data[usz(i)];
            island.setIndex = r.i32_();
            island.localIndex = r.i32_();
            island.islandId = r.i32_();
            island.constraintRemoveCount = r.i32_();
            array.create(&island.bodies);
            array.create(&island.contacts);
            array.create(&island.joints);
            desPodArray(r, &island.bodies);
            desPodArray(r, &island.contacts);
            desPodArray(r, &island.joints);
        }
    }

    // 10. Broad phase
    {
        const bp = &world.broadPhase;
        for (bp.trees[0..c.b3_bodyTypeCount]) |*tree| {
            desTree(r, tree);
        }
        desHashSet(r, &bp.pairSet);
        // The gathered moved siblings are per step scratch and stay at the shell's NULL
    }

    // 11. Constraint graph
    for (&world.constraintGraph.colors, 0..) |*color, k| {
        desGraphColor(r, color, k == c.B3_OVERFLOW_INDEX);
    }

    desNames(r, &world.names);

    return r.ok;
}
