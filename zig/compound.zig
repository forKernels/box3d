//! Port of src/compound.c: the compound shape. Capsule, hull, mesh and sphere children packed
//! into one blob with a baked dynamic tree; queries walk a tree view over that blob.
const std = @import("std");
const builtin = @import("builtin");
const base = @import("base.zig");
const c = base.c;
const verstable = @import("verstable.zig");

const Vec3 = c.b3Vec3;
const AABB = c.b3AABB;
const Transform = c.b3Transform;
const Compound = c.b3CompoundData;
const Material = c.b3SurfaceMaterial;

fn ix(i: anytype) usize {
    return @intCast(i);
}

/// A stack buffer left uninitialized as in the C: ReleaseSafe would otherwise fill
/// `undefined` with 0xaa, here once per tree leaf a cast visits.
inline fn uninit(comptime T: type) T {
    @setRuntimeSafety(false);
    var s: T = undefined;
    _ = &s;
    return s;
}

fn allocZero(comptime T: type, n: c_int) [*c]T {
    return @ptrCast(@alignCast(c.b3AllocZero(ix(n) * @sizeOf(T))));
}

fn free(comptime T: type, mem: [*c]T, n: c_int) void {
    c.b3Free(@ptrCast(mem), ix(n) * @sizeOf(T));
}

/// The array of T at `offset` bytes into the compound blob.
fn at(comptime T: type, compound: *const Compound, offset: anytype) [*]const T {
    const bytes: [*]const u8 = @ptrCast(compound);
    return @ptrCast(@alignCast(bytes + ix(offset)));
}

/// memcpy of `count` T to `offset` bytes into the blob.
fn copyInto(blob: [*]u8, offset: c_int, comptime T: type, source: [*c]const T, count: c_int) void {
    const n = ix(count) * @sizeOf(T);
    const bytes: [*]const u8 = @ptrCast(source);
    @memcpy(blob[ix(offset)..][0..n], bytes[0..n]);
}

/// A def array as a slice; the pointer may be null when the count is zero.
fn defSlice(comptime T: type, ptr: [*c]const T, count: c_int) []const T {
    if (count == 0) {
        return &.{};
    }
    const p: [*]const T = ptr;
    return p[0..ix(count)];
}

const SharedHull = extern struct {
    hull: [*c]const c.b3HullData,
    hullOffset: c_int,
};

const SharedMesh = extern struct {
    meshData: [*c]const c.b3MeshData,
    meshOffset: c_int,
};

const HullInstance = extern struct {
    transform: Transform,
    hullOffset: u32,
    materialIndex: u16,
    padding: u16,
};

const MeshInstance = extern struct {
    transform: Transform,
    scale: Vec3,
    meshOffset: u32,
    materialOffset: u32,
    materialCount: u32,
};

// review padding
comptime {
    std.debug.assert(@sizeOf(HullInstance) == @sizeOf(Transform) + @sizeOf(u32) + 2 * @sizeOf(u16));
    std.debug.assert(@sizeOf(c.b3CompoundCapsule) == @sizeOf(c.b3Capsule) + 2 * @sizeOf(u16));
    std.debug.assert(@sizeOf(c.b3CompoundSphere) == @sizeOf(c.b3Sphere) + 2 * @sizeOf(u16));
    std.debug.assert(@sizeOf(Compound) == @sizeOf(u64) + @sizeOf(AABB) + 16 * @sizeOf(c_int));
    std.debug.assert(@sizeOf(Material) == 40);
}

pub export fn b3GetCompoundMaterials(compound: *const Compound) ?[*]const Material {
    if (compound.materialOffset == 0) {
        return null;
    }

    return at(Material, compound, compound.materialOffset);
}

pub export fn b3GetCompoundCapsule(compound: *const Compound, index: c_int) c.b3CompoundCapsule {
    base.assert(0 <= index and index < compound.capsuleCount and compound.capsuleOffset > 0);

    if (compound.capsuleOffset == 0) {
        return .{};
    }

    return at(c.b3CompoundCapsule, compound, compound.capsuleOffset)[ix(index)];
}

pub export fn b3GetCompoundHull(compound: *const Compound, index: c_int) c.b3CompoundHull {
    base.assert(0 <= index and index < compound.hullCount and compound.hullOffset > 0);

    if (compound.hullOffset == 0) {
        return .{};
    }

    const instance = &at(HullInstance, compound, compound.hullOffset)[ix(index)];
    base.assert(instance.hullOffset >= ix(compound.hullOffset) + ix(compound.hullCount) * @sizeOf(HullInstance));
    return .{
        .hull = at(c.b3HullData, compound, instance.hullOffset),
        .transform = instance.transform,
        .materialIndex = instance.materialIndex,
    };
}

pub export fn b3GetCompoundMesh(compound: *const Compound, index: c_int) c.b3CompoundMesh {
    base.assert(0 <= index and index < compound.meshCount and compound.meshOffset > 0);

    if (compound.meshOffset == 0) {
        return .{};
    }

    const instance = &at(MeshInstance, compound, compound.meshOffset)[ix(index)];
    // The C bounds mesh instances by sizeof( b3HullInstance ), kept as is.
    base.assert(instance.meshOffset >= ix(compound.meshOffset) + ix(compound.meshCount) * @sizeOf(HullInstance));
    return .{
        .meshData = at(c.b3MeshData, compound, instance.meshOffset),
        .transform = instance.transform,
        .scale = instance.scale,
        .materialIndices = at(u16, compound, instance.materialOffset),
        .materialCount = @intCast(instance.materialCount),
    };
}

pub export fn b3GetCompoundSphere(compound: *const Compound, index: c_int) c.b3CompoundSphere {
    base.assert(0 <= index and index < compound.sphereCount and compound.sphereOffset > 0);

    if (compound.sphereOffset == 0) {
        return .{};
    }

    return at(c.b3CompoundSphere, compound, compound.sphereOffset)[ix(index)];
}

/// A child shape over zeroed union bytes, as the C compound literal leaves them.
fn childShape(comptime field: []const u8, shape: anytype, transform: Transform, materialIndices: [*c]const u16, materialCount: c_int, shapeType: c.b3ShapeType) c.b3ChildShape {
    var child = std.mem.zeroes(c.b3ChildShape);
    @field(child.unnamed_0, field) = shape;
    child.transform = transform;
    child.materialIndices = materialIndices;
    child.materialCount = materialCount;
    child.type = shapeType;
    return child;
}

pub export fn b3GetCompoundChild(compound: *const Compound, childIndexIn: c_int) c.b3ChildShape {
    var childIndex = childIndexIn;

    // Capsule?
    if (0 <= childIndex and childIndex < compound.capsuleCount) {
        base.assert(compound.capsuleOffset > 0);
        const capsule = &at(c.b3CompoundCapsule, compound, compound.capsuleOffset)[ix(childIndex)];
        return childShape("capsule", capsule.capsule, c.b3Transform_identity, &capsule.materialIndex, 1, c.b3_capsuleShape);
    }
    childIndex -= compound.capsuleCount;

    // Hull?
    if (0 <= childIndex and childIndex < compound.hullCount) {
        base.assert(compound.hullOffset > 0);
        const instance = &at(HullInstance, compound, compound.hullOffset)[ix(childIndex)];
        const hull = at(c.b3HullData, compound, instance.hullOffset);
        return childShape("hull", hull, instance.transform, &instance.materialIndex, 1, c.b3_hullShape);
    }
    childIndex -= compound.hullCount;

    // Mesh?
    if (0 <= childIndex and childIndex < compound.meshCount) {
        const compoundMesh = b3GetCompoundMesh(compound, childIndex);
        const mesh: c.b3Mesh = .{ .data = compoundMesh.meshData, .scale = compoundMesh.scale };
        return childShape("mesh", mesh, compoundMesh.transform, compoundMesh.materialIndices, compoundMesh.materialCount, c.b3_meshShape);
    }
    childIndex -= compound.meshCount;

    base.assert(0 <= childIndex and childIndex < compound.sphereCount);

    // Sphere?
    base.assert(compound.sphereOffset > 0);
    const sphere = &at(c.b3CompoundSphere, compound, compound.sphereOffset)[ix(childIndex)];
    return childShape("sphere", sphere.sphere, c.b3Transform_identity, &sphere.materialIndex, 1, c.b3_sphereShape);
}

// verstable.h's vt_wyhash: Wyhash with the default seed and secret, in native byte order
// and without the 32-bit path.

fn wymum(a: *u64, b: *u64) void {
    const r = @as(u128, a.*) * b.*;
    a.* = @truncate(r);
    b.* = @truncate(r >> 64);
}

fn wymix(a: u64, b: u64) u64 {
    var x = a;
    var y = b;
    wymum(&x, &y);
    return x ^ y;
}

fn wyr8(p: [*]const u8) u64 {
    return std.mem.readInt(u64, p[0..8], builtin.cpu.arch.endian());
}

fn wyr4(p: [*]const u8) u64 {
    return std.mem.readInt(u32, p[0..4], builtin.cpu.arch.endian());
}

fn wyr3(p: [*]const u8, k: usize) u64 {
    return (@as(u64, p[0]) << 16) | (@as(u64, p[k >> 1]) << 8) | p[k - 1];
}

fn wyhash(key: [*]const u8, len: usize) u64 {
    var p = key;
    var seed: u64 = 0xca813bf4c7abf0a9;
    var a: u64 = 0;
    var b: u64 = 0;
    if (len <= 16) {
        if (len >= 4) {
            a = (wyr4(p) << 32) | wyr4(p + ((len >> 3) << 2));
            b = (wyr4(p + len - 4) << 32) | wyr4(p + len - 4 - ((len >> 3) << 2));
        } else if (len > 0) {
            a = wyr3(p, len);
        }
    } else {
        var i = len;
        if (i >= 48) {
            var see1 = seed;
            var see2 = seed;
            while (true) {
                seed = wymix(wyr8(p) ^ 0x8bb84b93962eacc9, wyr8(p + 8) ^ seed);
                see1 = wymix(wyr8(p + 16) ^ 0x4b33a62ed433d4a3, wyr8(p + 24) ^ see1);
                see2 = wymix(wyr8(p + 32) ^ 0x4d5a2da51de1aa47, wyr8(p + 40) ^ see2);
                p += 48;
                i -= 48;
                if (i < 48) break;
            }
            seed ^= see1 ^ see2;
        }

        while (i > 16) {
            seed = wymix(wyr8(p) ^ 0x8bb84b93962eacc9, wyr8(p + 8) ^ seed);
            i -= 16;
            p += 16;
        }

        a = wyr8(p + i - 16);
        b = wyr8(p + i - 8);
    }

    a ^= 0x8bb84b93962eacc9;
    b ^= seed;
    wymum(&a, &b);
    return wymix(a ^ 0x2d358dccaa6c78a5 ^ len, b ^ 0x8bb84b93962eacc9);
}

fn hashMesh(mesh: *const c.b3MeshData) u64 {
    return wyhash(@ptrCast(mesh), ix(mesh.byteCount));
}

fn compareMeshes(mesh1: *const c.b3MeshData, mesh2: *const c.b3MeshData) bool {
    if (mesh1 == mesh2) {
        return true;
    }

    if (mesh1.byteCount != mesh2.byteCount) {
        return false;
    }

    const bytes1: [*]const u8 = @ptrCast(mesh1);
    const bytes2: [*]const u8 = @ptrCast(mesh2);
    const n = ix(mesh1.byteCount);
    return std.mem.eql(u8, bytes1[0..n], bytes2[0..n]);
}

fn hashMaterial(material: *const Material) u64 {
    base.assert(material.padding == 0);

    return wyhash(std.mem.asBytes(material), @sizeOf(Material));
}

fn compareMaterials(mat1: *const Material, mat2: *const Material) bool {
    base.assert(mat1.padding == 0 and mat2.padding == 0);

    if (mat1 == mat2) {
        return true;
    }

    return std.mem.eql(u8, std.mem.asBytes(mat1), std.mem.asBytes(mat2));
}

const MeshMap = verstable.Map(*const c.b3MeshData, c_int, hashMesh, compareMeshes);
const MaterialMap = verstable.Map(*const Material, c_int, hashMaterial, compareMaterials);

/// The shared index of `material` in `materials`, appended when new.
fn shareMaterial(map: *MaterialMap.Table, materials: [*c]Material, materialCount: *c_int, material: *const Material) u16 {
    // Look for an existing material.
    const itr = MaterialMap.getOrInsert(map, material, materialCount.*);

    // Get the shared material index.
    const materialIndex = itr.data.*.val;

    // Is this a new material?
    if (materialIndex == materialCount.*) {
        materials[ix(materialIndex)] = material.*;
        materialCount.* += 1;
    }

    return @truncate(@as(u32, @bitCast(materialIndex)));
}

fn createProxy(tree: *c.b3DynamicTree, aabb: AABB, childIndex: *c_int) void {
    _ = c.b3DynamicTree_CreateProxy(tree, aabb, ~@as(u64, 0), @intCast(childIndex.*));
    childIndex.* += 1;
}

pub export fn b3CreateCompound(def: *const c.b3CompoundDef) ?*Compound {
    const convexCount = def.capsuleCount + def.hullCount + def.sphereCount;
    const shapeCount = convexCount + def.meshCount;

    if (shapeCount >= c.B3_MAX_CHILD_SHAPES) {
        base.assert(false);
        return null;
    }

    var tree = c.b3DynamicTree_Create(shapeCount);

    var childIndex: c_int = 0;

    // Instances
    const capsuleCount = def.capsuleCount;
    const capsuleInstances = allocZero(c.b3CompoundCapsule, capsuleCount);
    const hullCount = def.hullCount;
    const hullInstances = allocZero(HullInstance, hullCount);
    const meshCount = def.meshCount;
    const meshInstances = allocZero(MeshInstance, meshCount);
    const sphereCount = def.sphereCount;
    const sphereInstances = allocZero(c.b3CompoundSphere, sphereCount);

    // Determine material capacity.
    var materialCapacity = convexCount;
    for (defSlice(c.b3CompoundMeshDef, def.meshes, def.meshCount)) |meshDef| {
        base.assert(meshDef.materialCount > 0);
        materialCapacity += meshDef.materialCount;
    }

    // Material map for convex material sharing. Mesh materials are not shared for simplicity.
    var materialMap: MaterialMap.Table = undefined;
    MaterialMap.init(&materialMap);
    _ = MaterialMap.reserve(&materialMap, ix(materialCapacity));
    const materials = allocZero(Material, materialCapacity);
    var materialCount: c_int = 0;

    const meshMaterialTotal = materialCapacity - convexCount;
    const meshMaterialStaging = allocZero(u16, meshMaterialTotal);
    var meshMaterialCursor: c_int = 0;

    for (defSlice(c.b3CompoundCapsuleDef, def.capsules, def.capsuleCount), 0..) |*capsuleDef, i| {
        capsuleInstances[i].capsule = capsuleDef.capsule;
        capsuleInstances[i].materialIndex = shareMaterial(&materialMap, materials, &materialCount, &capsuleDef.material);

        const aabb = c.b3ComputeCapsuleAABB(&capsuleDef.capsule, c.b3Transform_identity);
        createProxy(&tree, aabb, &childIndex);
    }

    // Hulls
    const sharedHulls = allocZero(SharedHull, hullCount);
    var sharedHullCount: c_int = 0;

    if (hullCount > 0) {
        var hullMap: c.b3HullMap = undefined;
        c.b3HullMap_init(&hullMap);
        _ = c.b3HullMap_reserve(&hullMap, ix(hullCount));

        for (defSlice(c.b3CompoundHullDef, def.hulls, hullCount), 0..) |*hullDef, i| {
            const hull = hullDef.hull;
            const aabb = c.b3ComputeHullAABB(hull, hullDef.transform);
            createProxy(&tree, aabb, &childIndex);

            hullInstances[i].materialIndex = shareMaterial(&materialMap, materials, &materialCount, &hullDef.material);
            hullInstances[i].transform = hullDef.transform;

            // Look for an existing matching hull
            const itr = c.b3HullMap_get_or_insert(&hullMap, hull, sharedHullCount);

            // Get the unique index for this hull
            const sharedHullIndex = itr.data.*.val;

            // The offset isn't known yet, so store the index of the shared hull
            hullInstances[i].hullOffset = @intCast(sharedHullIndex);

            // Is this a new hull?
            if (sharedHullIndex == sharedHullCount) {
                // Create a shared hull. The offset is determined below.
                sharedHulls[ix(sharedHullIndex)] = .{ .hull = hull, .hullOffset = c.B3_NULL_INDEX };
                sharedHullCount += 1;
            }
        }

        c.b3HullMap_cleanup(&hullMap);
    }

    // Meshes
    const sharedMeshes = allocZero(SharedMesh, meshCount);
    var sharedMeshCount: c_int = 0;

    if (meshCount > 0) {
        var meshMap: MeshMap.Table = undefined;
        MeshMap.init(&meshMap);
        _ = MeshMap.reserve(&meshMap, ix(meshCount));

        for (defSlice(c.b3CompoundMeshDef, def.meshes, meshCount), 0..) |*meshDef, i| {
            const meshData = meshDef.meshData;
            const aabb = c.b3ComputeMeshAABB(meshData, meshDef.transform, meshDef.scale);
            createProxy(&tree, aabb, &childIndex);

            // No effort to share mesh materials. It would be easier to do if the number of materials was limited.
            base.assert(meshData.*.materialCount == meshDef.materialCount);

            const meshMaterialStart = meshMaterialCursor;

            for (defSlice(Material, meshDef.materials, meshDef.materialCount)) |*material| {
                meshMaterialStaging[ix(meshMaterialCursor)] = shareMaterial(&materialMap, materials, &materialCount, material);
                meshMaterialCursor += 1;
            }

            // Look for an existing matching mesh.
            const itr = MeshMap.getOrInsert(&meshMap, meshData, sharedMeshCount);

            // Get the shared mesh index.
            const sharedMeshIndex = itr.data.*.val;

            // Create mesh instance.
            meshInstances[i].transform = meshDef.transform;
            meshInstances[i].scale = meshDef.scale;

            meshInstances[i].materialOffset = @intCast(meshMaterialStart);
            meshInstances[i].materialCount = @intCast(meshDef.materialCount);

            // The offset isn't known yet, so store the index of the shared mesh.
            meshInstances[i].meshOffset = @intCast(sharedMeshIndex);

            // Is this a new mesh?
            if (sharedMeshIndex == sharedMeshCount) {
                // Create a shared mesh. The offset is determined below.
                sharedMeshes[ix(sharedMeshIndex)] = .{ .meshData = meshData, .meshOffset = c.B3_NULL_INDEX };
                sharedMeshCount += 1;
            }
        }

        MeshMap.cleanup(&meshMap);
    }

    // Spheres
    for (defSlice(c.b3CompoundSphereDef, def.spheres, def.sphereCount), 0..) |*sphereDef, i| {
        sphereInstances[i].sphere = sphereDef.sphere;
        sphereInstances[i].materialIndex = shareMaterial(&materialMap, materials, &materialCount, &sphereDef.material);

        const aabb = c.b3ComputeSphereAABB(&sphereDef.sphere, c.b3Transform_identity);
        createProxy(&tree, aabb, &childIndex);
    }

    base.assert(materialCount <= materialCapacity);
    base.assert(materialCount <= std.math.maxInt(u16));
    base.assert(tree.proxyCount > 0);

    _ = c.b3DynamicTree_Rebuild(&tree, true);

    // Tree nodes. The rebuild is dense, so only the live nodes travel.
    var byteCount = c.b3AlignUp8(@sizeOf(Compound));
    const nodeOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(tree.nodeEnd) * @sizeOf(c.b3TreeNode));
    const materialOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(materialCount) * @sizeOf(Material));
    const capsuleOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(def.capsuleCount) * @sizeOf(c.b3CompoundCapsule));

    // Hull data layout has another level of indirection to allow for tight data packing
    // 1. hull instance array : hull count array of b3HullInstance with individual hull transforms and offsets
    // 2. heterogeneous array of shared hull data : each shared hull can have a different byte count, so direct indexing is not
    // possible
    const hullArrayOffset: c_int = @intCast(byteCount);

    // Array of hull instances
    byteCount += c.b3AlignUp8(ix(hullCount) * @sizeOf(HullInstance));

    // Packed shared hull blobs
    for (0..ix(sharedHullCount)) |i| {
        sharedHulls[i].hullOffset = @intCast(byteCount);
        byteCount += c.b3AlignUp8(ix(sharedHulls[i].hull.*.byteCount));
    }

    // Mesh data layout has another level of indirection to allow for tight data packing
    // 1. mesh instance array : mesh count array of b3MeshInstance with individual mesh transform, scale, and offset
    // 2. heterogeneous array of shared mesh data : each shared mesh can have a different byte count, so direct indexing is not
    // possible
    const meshArrayOffset: c_int = @intCast(byteCount);

    // Array of mesh instances
    byteCount += c.b3AlignUp8(ix(meshCount) * @sizeOf(MeshInstance));

    const meshMaterialMapOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(meshMaterialTotal) * @sizeOf(u16));

    // Packed shared mesh blobs
    for (0..ix(sharedMeshCount)) |i| {
        sharedMeshes[i].meshOffset = @intCast(byteCount);
        byteCount += c.b3AlignUp8(ix(sharedMeshes[i].meshData.*.byteCount));
    }

    const sphereOffset: c_int = @intCast(byteCount);
    byteCount += c.b3AlignUp8(ix(def.sphereCount) * @sizeOf(c.b3CompoundSphere));

    const blob: [*]u8 = @ptrCast(c.b3Alloc(byteCount).?);
    @memset(blob[0..byteCount], 0);
    const compound: *Compound = @ptrCast(@alignCast(blob));

    compound.version = c.B3_COMPOUND_VERSION;
    compound.byteCount = @intCast(byteCount);
    compound.nodeOffset = nodeOffset;
    compound.bounds = c.b3DynamicTree_GetRootBounds(&tree);
    compound.treeHeight = c.b3DynamicTree_GetHeight(&tree);
    compound.nodeCount = tree.nodeEnd;
    compound.materialOffset = materialOffset;
    compound.materialCount = materialCount;
    compound.capsuleOffset = capsuleOffset;
    compound.capsuleCount = capsuleCount;
    compound.hullOffset = hullArrayOffset;
    compound.hullCount = hullCount;
    compound.meshOffset = meshArrayOffset;
    compound.meshCount = meshCount;
    compound.sphereOffset = sphereOffset;
    compound.sphereCount = sphereCount;

    // Tree nodes
    copyInto(blob, nodeOffset, c.b3TreeNode, tree.nodes, tree.nodeEnd);

    // Materials
    base.assert(materialCount > 0);
    if (materials != null) {
        copyInto(blob, materialOffset, Material, materials, materialCount);
    }

    // Capsules
    if (def.capsuleCount > 0) {
        base.assert(compound.capsuleOffset > 0);
        copyInto(blob, capsuleOffset, c.b3CompoundCapsule, capsuleInstances, capsuleCount);
    }

    // Hulls
    for (0..ix(hullCount)) |i| {
        // Fix up offsets
        const sharedIndex: c_int = @intCast(hullInstances[i].hullOffset);
        base.assert(0 <= sharedIndex and sharedIndex < sharedHullCount);
        hullInstances[i].hullOffset = @intCast(sharedHulls[ix(sharedIndex)].hullOffset);
    }

    if (hullCount > 0) {
        copyInto(blob, hullArrayOffset, HullInstance, hullInstances, hullCount);
    }

    for (0..ix(sharedHullCount)) |i| {
        const hull = sharedHulls[i].hull;
        copyInto(blob, sharedHulls[i].hullOffset, u8, @ptrCast(hull), hull.*.byteCount);
    }

    compound.sharedHullCount = sharedHullCount;

    // Meshes
    for (0..ix(meshCount)) |i| {
        // Fix up offsets
        const sharedIndex: c_int = @intCast(meshInstances[i].meshOffset);
        base.assert(0 <= sharedIndex and sharedIndex < sharedMeshCount);
        meshInstances[i].meshOffset = @intCast(sharedMeshes[ix(sharedIndex)].meshOffset);

        const materialStart = meshInstances[i].materialOffset;
        meshInstances[i].materialOffset = @as(u32, @intCast(meshMaterialMapOffset)) + materialStart * @sizeOf(u16);
    }

    if (meshCount > 0) {
        copyInto(blob, meshArrayOffset, MeshInstance, meshInstances, meshCount);
    }

    if (meshMaterialTotal > 0) {
        copyInto(blob, meshMaterialMapOffset, u16, meshMaterialStaging, meshMaterialTotal);
    }

    for (0..ix(sharedMeshCount)) |i| {
        const meshData = sharedMeshes[i].meshData;
        copyInto(blob, sharedMeshes[i].meshOffset, u8, @ptrCast(meshData), meshData.*.byteCount);
    }

    compound.sharedMeshCount = sharedMeshCount;

    // Spheres
    if (def.sphereCount > 0) {
        base.assert(compound.sphereOffset > 0);
        copyInto(blob, sphereOffset, c.b3CompoundSphere, sphereInstances, sphereCount);
    }

    MaterialMap.cleanup(&materialMap);
    free(SharedHull, sharedHulls, hullCount);
    free(SharedMesh, sharedMeshes, meshCount);
    free(c.b3CompoundCapsule, capsuleInstances, capsuleCount);
    free(HullInstance, hullInstances, hullCount);
    free(MeshInstance, meshInstances, meshCount);
    free(c.b3CompoundSphere, sphereInstances, sphereCount);
    free(Material, materials, materialCapacity);
    free(u16, meshMaterialStaging, meshMaterialTotal);
    c.b3DynamicTree_Destroy(&tree);

    return compound;
}

pub export fn b3DestroyCompound(compound: *Compound) void {
    c.b3Free(compound, ix(compound.byteCount));
}

/// Checks a compound blob from outside (a recording). The bytes may sit at any alignment.
pub export fn b3ValidateCompound(bytes: ?[*]const u8, byteCount: c_int) ?*align(1) const Compound {
    const data = bytes orelse return null;
    if (byteCount < @sizeOf(Compound)) {
        return null;
    }

    const compound: *align(1) const Compound = @ptrCast(data);
    if (compound.version != c.B3_COMPOUND_VERSION) {
        return null;
    }

    if (compound.byteCount != byteCount) {
        return null;
    }

    if (compound.nodeOffset < @sizeOf(Compound) or (compound.nodeOffset & 7) != 0) {
        return null;
    }

    if (compound.nodeCount < 2) {
        return null;
    }

    const nodeEnd = @as(i64, compound.nodeOffset) + @as(i64, compound.nodeCount) * @sizeOf(c.b3TreeNode);
    if (nodeEnd > byteCount) {
        return null;
    }

    return compound;
}

pub export fn b3ComputeCompoundAABB(shape: *const Compound, transform: Transform) AABB {
    return c.b3AABB_Transform(transform, shape.bounds);
}

const OverlapContext = struct {
    compound: *const Compound,
    // proxy in the compound frame
    proxy: c.b3ShapeProxy,
    overlap: bool,
};

fn overlapCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const childIndex: c_int = @intCast(userData);
    const overlapContext: *OverlapContext = @ptrCast(@alignCast(context));
    const child = b3GetCompoundChild(overlapContext.compound, childIndex);
    const proxy = &overlapContext.proxy;

    const overlap = switch (child.type) {
        c.b3_capsuleShape => c.b3OverlapCapsule(&child.unnamed_0.capsule, child.transform, proxy),
        c.b3_hullShape => c.b3OverlapHull(child.unnamed_0.hull, child.transform, proxy),
        c.b3_meshShape => c.b3OverlapMesh(&child.unnamed_0.mesh, child.transform, proxy),
        c.b3_sphereShape => c.b3OverlapSphere(&child.unnamed_0.sphere, child.transform, proxy),
        else => blk: {
            base.assert(false);
            break :blk false;
        },
    };

    if (overlap) {
        // Done
        overlapContext.overlap = true;
        return false;
    }

    // Continue the query if there is no overlap
    return true;
}

// This is dealing with multiple transforms:
// - the compound shape transform
// - the compound child shape transforms
pub export fn b3OverlapCompound(shape: *const Compound, shapeTransform: Transform, proxy: *const c.b3ShapeProxy) bool {
    base.assert(0 < proxy.count and proxy.count <= c.B3_MAX_SHAPE_CAST_POINTS);

    // Use local proxy.
    var buffer = uninit([c.B3_MAX_SHAPE_CAST_POINTS]Vec3);
    var context: OverlapContext = .{
        .compound = shape,
        .proxy = c.b3MakeLocalProxy(proxy, shapeTransform, &buffer),
        .overlap = false,
    };

    const aabb = c.b3ComputeProxyAABB(&context.proxy);

    // This query must be in the compound frame.
    const view = c.b3GetCompoundTreeView(shape);
    _ = c.b3TreeView_Query(&view, aabb, ~@as(u64, 0), false, &overlapCallback, &context);

    return context.overlap;
}

const CastContext = struct {
    compound: *const Compound,
    output: *c.b3CastOutput,
    // origin of the shape cast, the box cast callback only carries the advancing fraction
    shapeInput: ?*const c.b3ShapeCastInput,
};

/// The ray or shape cast of one child in its local space, the material index mapped to the
/// compound's table.
fn castChild(child: *const c.b3ChildShape, localInput: anytype) c.b3CastOutput {
    const ray = @TypeOf(localInput) == *const c.b3RayCastInput;
    var output: c.b3CastOutput = .{};

    switch (child.type) {
        c.b3_capsuleShape => {
            const capsule = &child.unnamed_0.capsule;
            output = if (ray) c.b3RayCastCapsule(capsule, localInput) else c.b3ShapeCastCapsule(capsule, localInput);
            output.materialIndex = child.materialIndices[0];
        },

        c.b3_hullShape => {
            const hull = child.unnamed_0.hull;
            output = if (ray) c.b3RayCastHull(hull, localInput) else c.b3ShapeCastHull(hull, localInput);
            output.materialIndex = child.materialIndices[0];
        },

        c.b3_meshShape => {
            const mesh = &child.unnamed_0.mesh;
            output = if (ray) c.b3RayCastMesh(mesh, localInput) else c.b3ShapeCastMesh(mesh, localInput);
            base.assert(0 <= output.materialIndex and output.materialIndex < child.materialCount);
            output.materialIndex = child.materialIndices[ix(output.materialIndex)];
        },

        c.b3_sphereShape => {
            const sphere = &child.unnamed_0.sphere;
            output = if (ray) c.b3RayCastSphere(sphere, localInput) else c.b3ShapeCastSphere(sphere, localInput);
            output.materialIndex = child.materialIndices[0];
        },

        else => base.assert(false),
    }

    return output;
}

/// A hit back in the compound frame, recorded; the fraction the tree cast continues with.
fn reportCast(castContext: *CastContext, child: *const c.b3ChildShape, childIndex: c_int, castOutput: c.b3CastOutput, maxFraction: f32) f32 {
    var output = castOutput;
    if (output.hit) {
        output.point = c.b3TransformPoint(child.transform, output.point);
        output.normal = c.b3RotateVector(child.transform.q, output.normal);
        output.childIndex = childIndex;
        castContext.output.* = output;
        return output.fraction;
    }

    return maxFraction;
}

fn rayCastCallback(input: [*c]const c.b3RayCastInput, proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) f32 {
    _ = proxyId;

    const castContext: *CastContext = @ptrCast(@alignCast(context));
    const childIndex: c_int = @intCast(userData);
    const child = b3GetCompoundChild(castContext.compound, childIndex);

    // Get the input in child local space.
    var localInput = input.*;
    localInput.origin = c.b3InvTransformPoint(child.transform, input.*.origin);
    localInput.translation = c.b3InvRotateVector(child.transform.q, input.*.translation);

    const output = castChild(&child, @as(*const c.b3RayCastInput, &localInput));
    return reportCast(castContext, &child, childIndex, output, input.*.maxFraction);
}

pub export fn b3RayCastCompound(shape: *const Compound, input: *const c.b3RayCastInput) c.b3CastOutput {
    var result: c.b3CastOutput = .{};

    var context: CastContext = .{ .compound = shape, .output = &result, .shapeInput = null };
    const view = c.b3GetCompoundTreeView(shape);
    _ = c.b3TreeView_RayCast(&view, input, ~@as(u64, 0), false, &rayCastCallback, &context);
    return result;
}

fn shapeCastCallback(input: [*c]const c.b3BoxCastInput, proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) f32 {
    _ = proxyId;

    const castContext: *CastContext = @ptrCast(@alignCast(context));
    const shapeInput = castContext.shapeInput.?;
    const childIndex: c_int = @intCast(userData);
    const child = b3GetCompoundChild(castContext.compound, childIndex);

    // Get the input in the child local space.
    var localPoints = uninit([c.B3_MAX_SHAPE_CAST_POINTS]Vec3);
    const localInput: c.b3ShapeCastInput = .{
        .proxy = c.b3MakeLocalProxy(&shapeInput.proxy, child.transform, &localPoints),
        .translation = c.b3InvRotateVector(child.transform.q, shapeInput.translation),
        .maxFraction = input.*.maxFraction,
        .canEncroach = shapeInput.canEncroach,
    };

    const output = castChild(&child, &localInput);
    return reportCast(castContext, &child, childIndex, output, input.*.maxFraction);
}

pub export fn b3ShapeCastCompound(shape: *const Compound, input: *const c.b3ShapeCastInput) c.b3CastOutput {
    var result: c.b3CastOutput = .{};

    if (input.proxy.count == 0) {
        return result;
    }

    var context: CastContext = .{ .compound = shape, .output = &result, .shapeInput = input };

    // The compound tree is in the compound local frame, so the proxy box needs no origin offset
    const box = c.b3MakeAABB(input.proxy.points, input.proxy.count, input.proxy.radius);
    const treeInput: c.b3BoxCastInput = .{ .box = box, .translation = input.translation, .maxFraction = input.maxFraction };
    const view = c.b3GetCompoundTreeView(shape);
    _ = c.b3TreeView_BoxCast(&view, &treeInput, ~@as(u64, 0), false, &shapeCastCallback, &context);
    return result;
}

const QueryContext = struct {
    compound: *const Compound,
    fcn: *const c.b3CompoundQueryFcn,
    userContext: ?*anyopaque,
};

fn treeQueryCallback(proxyId: c_int, userData: u64, treeContext: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;
    const context: *QueryContext = @ptrCast(@alignCast(treeContext));
    return context.fcn(context.compound, @intCast(userData), context.userContext);
}

pub export fn b3QueryCompound(compound: *const Compound, aabb: AABB, fcn: *const c.b3CompoundQueryFcn, context: ?*anyopaque) void {
    var compoundContext: QueryContext = .{ .compound = compound, .fcn = fcn, .userContext = context };

    const view = c.b3GetCompoundTreeView(compound);
    _ = c.b3TreeView_Query(&view, aabb, c.B3_DEFAULT_MASK_BITS, false, &treeQueryCallback, &compoundContext);
}

// b3CompoundTimeOfImpact is declared in compound.h but its C body is under #if 0: not ported.

// xf = xfP * xfC
pub export fn b3MakeCompoundChildSweep(compoundTransform: Transform, childTransform: Transform) c.b3Sweep {
    const xf = c.b3MulTransforms(compoundTransform, childTransform);
    return .{
        .localCenter = c.b3Vec3_zero,
        .c1 = xf.p,
        .c2 = xf.p,
        .q1 = xf.q,
        .q2 = xf.q,
    };
}

const MoverContext = struct {
    compound: *const Compound,
    planes: [*]c.b3PlaneResult,
    planeCapacity: c_int,
    planeCount: c_int,
    mover: c.b3Capsule,
};

fn moverCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const childIndex: c_int = @intCast(userData);
    const moverContext: *MoverContext = @ptrCast(@alignCast(context));
    const child = b3GetCompoundChild(moverContext.compound, childIndex);

    // Transform mover to child space
    const localMover: c.b3Capsule = .{
        .center1 = c.b3InvTransformPoint(child.transform, moverContext.mover.center1),
        .center2 = c.b3InvTransformPoint(child.transform, moverContext.mover.center2),
        .radius = moverContext.mover.radius,
    };

    const capacity = moverContext.planeCapacity - moverContext.planeCount;
    base.assert(capacity > 0);

    const planes = moverContext.planes + ix(moverContext.planeCount);

    const planeCount: c_int = switch (child.type) {
        c.b3_capsuleShape => c.b3CollideMoverAndCapsule(planes, &child.unnamed_0.capsule, &localMover),
        c.b3_hullShape => c.b3CollideMoverAndHull(planes, child.unnamed_0.hull, &localMover),
        c.b3_meshShape => c.b3CollideMoverAndMesh(planes, capacity, &child.unnamed_0.mesh, &localMover),
        c.b3_sphereShape => c.b3CollideMoverAndSphere(planes, &child.unnamed_0.sphere, &localMover),
        else => blk: {
            base.assert(false);
            break :blk 0;
        },
    };

    // Transform results back to shape space
    for (planes[0..ix(planeCount)]) |*plane| {
        plane.plane.normal = c.b3RotateVector(child.transform.q, plane.plane.normal);
        plane.point = c.b3TransformPoint(child.transform, plane.point);

        plane.childIndex = childIndex;
        base.assert(0 <= plane.materialIndex and plane.materialIndex < child.materialCount);
        plane.materialIndex = child.materialIndices[ix(plane.materialIndex)];
    }

    moverContext.planeCount += planeCount;

    // Continue query while there is room for more planes
    return moverContext.planeCount < moverContext.planeCapacity;
}

pub export fn b3CollideMoverAndCompound(planes: [*]c.b3PlaneResult, capacity: c_int, shape: *const Compound, mover: *const c.b3Capsule) c_int {
    var context: MoverContext = .{
        .compound = shape,
        .planes = planes,
        .planeCapacity = capacity,
        .planeCount = 0,
        .mover = mover.*,
    };

    var aabb: AABB = .{
        .lowerBound = c.b3Min(mover.center1, mover.center2),
        .upperBound = c.b3Max(mover.center1, mover.center2),
    };
    const r: Vec3 = .{ .x = mover.radius, .y = mover.radius, .z = mover.radius };
    aabb.lowerBound = c.b3Sub(aabb.lowerBound, r);
    aabb.upperBound = c.b3Add(aabb.upperBound, r);

    const view = c.b3GetCompoundTreeView(shape);
    _ = c.b3TreeView_Query(&view, aabb, ~@as(u64, 0), false, &moverCallback, &context);

    return context.planeCount;
}

test "wyhash matches verstable.h's vt_wyhash" {
    // From the C vt_wyhash over bytes i * 37 + 11, at lengths covering each branch.
    const vectors = [_]struct { usize, u64 }{
        .{ 0, 0x93228a4de0eec5a2 },
        .{ 1, 0x568a86e1eb48f85e },
        .{ 2, 0x62c4d2cf0cabaa7a },
        .{ 3, 0x918ad54113cd1ff2 },
        .{ 4, 0xbac5b23f59b4caf8 },
        .{ 7, 0xfab2f1a798eef84a },
        .{ 8, 0x96d6d732417cc1a2 },
        .{ 15, 0x0459ae885ccf293e },
        .{ 16, 0x857e6cd92961fb56 },
        .{ 17, 0x32fac1e1afce6651 },
        .{ 24, 0x4e7603c3af1f98da },
        .{ 40, 0x9f501a5f25c94265 },
        .{ 47, 0x5e47a6d38eab463c },
        .{ 48, 0x62a44d0c6ca2649d },
        .{ 49, 0x1a9006c8dc3539ed },
        .{ 95, 0xa4e4944486363386 },
        .{ 96, 0x85642ae2fd8ae29f },
        .{ 100, 0xd31625fee79b7998 },
        .{ 152, 0x7b9196be23f52a80 },
        .{ 200, 0x405e0f6d28e91f2e },
    };
    var bytes: [200]u8 = undefined;
    for (&bytes, 0..) |*byte, i| byte.* = @truncate(i * 37 + 11);
    for (vectors) |v| try std.testing.expectEqual(v[1], wyhash(&bytes, v[0]));
}
