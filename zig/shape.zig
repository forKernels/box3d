//! Port of src/shape.c.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

const validation = @import("build_options").assert;

/// B3_VALIDATE: debug-only checks, on with -Dassert=true as upstream's BOX3D_VALIDATE CI.
inline fn validate(ok: bool) void {
    if (validation) base.assert(ok);
}

/// B3_CHECK_INPUT / B3_CHECK_INPUT_RETURN: bad input is skipped even in release builds.
fn checkInput(ok: bool, comptime condition: [*:0]const u8, comptime func: [*:0]const u8) bool {
    if (!ok) {
        c.b3Log("invalid input: %s in %s\n", condition, func);
        base.assert(ok);
    }
    return ok;
}

/// B3_REC: record a void op. The branch is free when recording is off.
fn rec(world: *c.b3World, comptime name: []const u8, args: @field(c, "b3RecArgs_" ++ name)) void {
    if (world.recording != null) @field(c, "b3RecWrite_" ++ name)(world.recording, &args);
}

/// B3_REC_CREATE: record a create op with the id it returned.
fn recCreate(world: *c.b3World, comptime name: []const u8, id: c.b3ShapeId, args: @field(c, "b3RecArgs_" ++ name)) void {
    if (world.recording != null) @field(c, "b3RecWriteRet_" ++ name)(world.recording, &args, id);
}

/// b3GetUnlockedWorld as an optional: NULL when the world is locked or invalid.
fn unlockedWorld(index: u16) ?*c.b3World {
    return c.b3GetUnlockedWorld(index);
}

/// b3GetWorld as an optional, for the callers that check it.
fn getWorld(index: u16) ?*c.b3World {
    return c.b3GetWorld(index);
}

/// B3_LINEAR_SLOP: c.B3_LINEAR_SLOP calls b3GetLengthUnitsPerMeter at comptime.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

/// B3_SPECULATIVE_DISTANCE (4 * B3_LINEAR_SLOP), same reason as linearSlop().
fn speculativeDistance() f32 {
    return 4.0 * linearSlop();
}

/// B3_MAX_AABB_MARGIN, same reason as linearSlop().
fn maxAabbMargin() f32 {
    return 0.05 * c.b3GetLengthUnitsPerMeter();
}

/// B3_PROXY_TYPE
fn proxyTypeOf(key: c_int) c.b3BodyType {
    return @intCast(key & 3);
}

/// A shape flag as the uint8_t flags word holds it.
fn flag8(flag: c_int) u8 {
    return @intCast(flag);
}

/// `cond ? flag : 0` on the uint8_t flags word.
fn flagIf(cond: bool, flag: c_int) u8 {
    return if (cond) flag8(flag) else 0;
}

fn bits(flag: c_int) u32 {
    return @intCast(flag);
}

/// shape.h b3GetShapeMaterials (translate-c drops the C's const cast).
fn shapeMaterials(shape: *const c.b3Shape) [*]c.b3SurfaceMaterial {
    if (shape.materials != null) return shape.materials;
    return @ptrCast(@constCast(&shape.material));
}

fn getShape(world: *c.b3World, shapeId: c.b3ShapeId) *c.b3Shape {
    const id = shapeId.index1 - 1;
    const shape = array.get(&world.shapes, id);
    base.assert(shape.id == id and shape.generation == shapeId.generation);
    return shape;
}

fn computeShapeMargin(shape: *c.b3Shape) f32 {
    var margin: f32 = 0.0;

    switch (shape.type) {
        c.b3_sphereShape => {
            margin = shape.unnamed_0.sphere.radius;
        },

        c.b3_capsuleShape => {
            margin = 0.5 * c.b3Distance(shape.unnamed_0.capsule.center2, shape.unnamed_0.capsule.center1) + shape.unnamed_0.capsule.radius;
        },

        c.b3_hullShape => {
            const hull = shape.unnamed_0.hull;
            const points = c.b3GetHullPoints(hull);
            var maxExtentSqr: f32 = 0.0;
            const count = hull.*.vertexCount;
            var i: c_int = 0;
            while (i < count) : (i += 1) {
                const distSqr = c.b3DistanceSquared(points[@intCast(i)], hull.*.center);
                maxExtentSqr = c.b3MaxFloat(maxExtentSqr, distSqr);
            }
            margin = @sqrt(maxExtentSqr);
        },

        c.b3_meshShape, c.b3_heightShape, c.b3_compoundShape => {
            // Static-only shapes: broadphase uses speculative distance for static
            // proxies, so the per-shape margin is never consumed in practice.
            // Return the cap so any incidental use is generous.
            return maxAabbMargin();
        },

        else => {
            validate(false);
            return maxAabbMargin();
        },
    }

    return c.b3MinFloat(maxAabbMargin(), c.B3_AABB_MARGIN_FRACTION * margin);
}

fn updateShapeAABBs(shape: *c.b3Shape, fatAABB: *c.b3AABB, transform: c.b3WorldTransform, proxyType: c.b3BodyType) void {
    // Compute a bounding box with a speculative margin
    const speculative = speculativeDistance();
    const aabbMargin = shape.aabbMargin;

    const aabb = b3ComputeFatShapeAABB(shape, transform, speculative);
    shape.aabb = aabb;

    // Smaller margin for static bodies. Cannot be zero due to TOI tolerance.
    const margin = if (proxyType == c.b3_staticBody) speculative else aabbMargin;
    fatAABB.* = c.b3AABB_Inflate(aabb, margin);
}

fn createShapeInternal(world: *c.b3World, body: *c.b3Body, bodyTransform: c.b3WorldTransform, def: *const c.b3ShapeDef, geometry: ?*const anyopaque, shapeType: c.b3ShapeType, shapeTransform: c.b3Transform, scale: c.b3Vec3, haveShapeTransform: bool) ?*c.b3Shape {
    const shapeId = c.b3AllocId(&world.shapeIdPool);

    if (shapeId == world.shapes.count) {
        array.push(&world.shapes, std.mem.zeroes(c.b3Shape));
        array.push(&world.fatAABBs, std.mem.zeroes(c.b3AABB));
    } else {
        base.assert(array.get(&world.shapes, shapeId).id == c.B3_NULL_INDEX);
    }

    base.assert(world.fatAABBs.count == world.shapes.count);

    const shape = array.get(&world.shapes, shapeId);

    switch (shapeType) {
        c.b3_capsuleShape => shape.unnamed_0.capsule = @as(*const c.b3Capsule, @ptrCast(@alignCast(geometry))).*,

        c.b3_compoundShape => {
            // Compounds must be a static and not a sensor
            base.assert(body.type == c.b3_staticBody);
            base.assert(def.isSensor == false);
            shape.unnamed_0.compound = @ptrCast(@alignCast(geometry));
        },

        c.b3_sphereShape => shape.unnamed_0.sphere = @as(*const c.b3Sphere, @ptrCast(@alignCast(geometry))).*,

        c.b3_hullShape => {
            if (haveShapeTransform) {
                // The transform and non-uniform scale are baked into fresh data, then shared.
                const baked = c.b3CloneAndTransformHull(@ptrCast(@alignCast(geometry)), shapeTransform, scale);
                if (baked == null) {
                    // This can fail to produce a valid hull in extreme cases
                    c.b3FreeId(&world.shapeIdPool, shapeId);
                    shape.id = c.B3_NULL_INDEX;
                    return null;
                }

                shape.unnamed_0.hull = c.b3AddOwnedHullToDatabase(world, baked);
            } else {
                shape.unnamed_0.hull = c.b3AddHullToDatabase(world, @ptrCast(@alignCast(geometry)));
            }
        },

        c.b3_meshShape => {
            shape.unnamed_0.mesh.data = @ptrCast(@alignCast(geometry));
            shape.unnamed_0.mesh.scale = c.b3SafeScale(scale);
        },

        c.b3_heightShape => shape.unnamed_0.heightField = @ptrCast(@alignCast(geometry)),

        else => base.assert(false),
    }

    shape.id = shapeId;
    shape.bodyId = body.id;
    shape.type = shapeType;
    shape.density = def.density;
    shape.explosionScale = def.explosionScale;
    shape.filter = def.filter;
    shape.userData = def.userData;
    shape.userShape = null;
    shape.flags = 0;
    shape.flags |= flagIf(def.enableSensorEvents, c.b3_enableSensorEvents);
    shape.flags |= flagIf(def.enableContactEvents, c.b3_enableContactEvents);
    shape.flags |= flagIf(def.enableCustomFiltering, c.b3_enableCustomFiltering);
    shape.flags |= flagIf(def.enableHitEvents, c.b3_enableHitEvents);
    shape.flags |= flagIf(def.enablePreSolveEvents, c.b3_enablePreSolveEvents);
    shape.flags |= flagIf(def.enableSpeculativeContact, c.b3_enableSpeculative);
    shape.proxyKey = c.B3_NULL_INDEX;
    shape.localCentroid = b3GetShapeCentroid(shape);
    shape.aabbMargin = computeShapeMargin(shape);
    shape.aabb = .{ .lowerBound = c.b3Vec3_zero, .upperBound = c.b3Vec3_zero };
    array.get(&world.fatAABBs, shapeId).* = .{ .lowerBound = c.b3Vec3_zero, .upperBound = c.b3Vec3_zero };
    shape.nameId = c.b3AddName(&world.names, def.name);
    shape.generation +%= 1;

    if (shape.type == c.b3_compoundShape) {
        world.compoundShapeCount += 1;

        // Own a copy of the compound materials so every shape frees its array the same way. Compounds
        // are few, so the copy is cheap and avoids aliasing the geometry blob.
        const materialCount = shape.unnamed_0.compound.*.materialCount;
        shape.materialCount = materialCount;
        shape.materials = @ptrCast(@alignCast(c.b3Alloc(materialBytes(materialCount))));
        copyMaterials(shape.materials, c.b3GetCompoundMaterials(shape.unnamed_0.compound), materialCount);
    } else if (def.materialCount > 1 and def.materials != null) {
        // Per triangle materials need a heap array.
        shape.materialCount = def.materialCount;
        shape.materials = @ptrCast(@alignCast(c.b3Alloc(materialBytes(def.materialCount))));
        copyMaterials(shape.materials, def.materials, def.materialCount);
    } else {
        // The common case is one material, stored inline with no allocation.
        shape.material = if (def.materialCount == 1 and def.materials != null) def.materials[0] else def.baseMaterial;
        shape.materialCount = 1;
        shape.materials = null;
    }

    if (body.setIndex != c.b3_disabledSet) {
        const proxyType = body.type;
        const forcePairCreation = def.invokeContactCreation and shape.type != c.b3_compoundShape;
        b3CreateShapeProxy(world, shape, proxyType, bodyTransform, forcePairCreation);
    }

    // Add to shape doubly linked list
    if (body.headShapeId != c.B3_NULL_INDEX) {
        const headShape = array.get(&world.shapes, body.headShapeId);
        headShape.prevShapeId = shapeId;
    }

    shape.prevShapeId = c.B3_NULL_INDEX;
    shape.nextShapeId = body.headShapeId;
    body.headShapeId = shapeId;
    body.shapeCount += 1;

    if (def.isSensor) {
        shape.sensorIndex = world.sensors.count;
        const sensor = array.emplace(&world.sensors);
        array.createN(&sensor.hits, 4);
        array.createN(&sensor.overlaps1, 16);
        array.createN(&sensor.overlaps2, 16);
        sensor.shapeId = shapeId;
    } else {
        shape.sensorIndex = c.B3_NULL_INDEX;
    }

    c.b3ValidateSolverSets(world);

    return shape;
}

/// count * sizeof( b3SurfaceMaterial ) as the size_t the C computes.
fn materialBytes(count: c_int) usize {
    return @as(usize, @intCast(count)) * @sizeOf(c.b3SurfaceMaterial);
}

/// memcpy of count materials.
fn copyMaterials(dst: [*c]c.b3SurfaceMaterial, src: [*c]const c.b3SurfaceMaterial, count: c_int) void {
    const n = materialBytes(count);
    if (n > 0) @memcpy(@as([*]u8, @ptrCast(dst))[0..n], @as([*]const u8, @ptrCast(src))[0..n]);
}

fn isValidMaterial(material: *const c.b3SurfaceMaterial) bool {
    return c.b3IsValidFloat(material.friction) and material.friction >= 0.0 and c.b3IsValidFloat(material.restitution) and
        material.restitution >= 0.0 and c.b3IsValidFloat(material.rollingResistance) and
        material.rollingResistance >= 0.0 and c.b3IsValidVec3(material.tangentVelocity);
}

fn isValidSphere(sphere: *const c.b3Sphere) bool {
    return c.b3IsValidVec3(sphere.center) and c.b3IsValidFloat(sphere.radius) and sphere.radius >= 0.0;
}

fn isValidCapsule(capsule: *const c.b3Capsule) bool {
    return c.b3IsValidVec3(capsule.center1) and c.b3IsValidVec3(capsule.center2) and c.b3IsValidFloat(capsule.radius) and
        capsule.radius >= 0.0;
}

fn createShape(bodyId: c.b3BodyId, def: *const c.b3ShapeDef, geometry: ?*const anyopaque, shapeType: c.b3ShapeType, transform: c.b3Transform, scale: c.b3Vec3, haveTransform: bool) c.b3ShapeId {
    const func = "b3CreateShape";
    base.assert(def.internalValue == c.B3_SECRET_COOKIE);
    if (!checkInput(c.b3IsValidFloat(def.density) and def.density >= 0.0, "b3IsValidFloat( def->density ) && def->density >= 0.0f", func)) return c.b3_nullShapeId;
    if (!checkInput(isValidMaterial(&def.baseMaterial), "b3IsValidMaterial( &def->baseMaterial )", func)) return c.b3_nullShapeId;

    const world = unlockedWorld(bodyId.world0) orelse return .{};

    if (world.shapes.count == c.B3_MAX_SHAPES and world.shapeIdPool.freeArray.count == 0) {
        base.assert(false);
        return c.b3_nullShapeId;
    }

    const body: *c.b3Body = c.b3GetBodyFullId(world, bodyId);
    if (body.type != c.b3_staticBody and (shapeType == c.b3_compoundShape or shapeType == c.b3_heightShape)) {
        // Compound and height shapes must be on static bodies.
        return c.b3_nullShapeId;
    }

    world.locked = true;

    const bodyTransform = c.b3GetBodyTransformQuick(world, body);

    const shape = createShapeInternal(world, body, bodyTransform, def, geometry, shapeType, transform, scale, haveTransform) orelse {
        world.locked = false;
        return c.b3_nullShapeId;
    };

    if (def.updateBodyMass == true) {
        c.b3UpdateBodyMassData(world, body);
    } else if ((body.flags & bits(c.b3_dirtyMass)) == 0) {
        body.flags |= bits(c.b3_dirtyMass);
        c.b3SyncBodyFlags(world, body);
    }

    c.b3ValidateSolverSets(world);

    const id: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = bodyId.world0, .generation = shape.generation };

    world.locked = false;

    return id;
}

pub export fn b3CreateSphereShape(bodyId: c.b3BodyId, def: *const c.b3ShapeDef, sphere: ?*const c.b3Sphere) c.b3ShapeId {
    if (!checkInput(sphere != null and isValidSphere(sphere.?), "sphere != NULL && b3IsValidSphere( sphere )", "b3CreateSphereShape")) return c.b3_nullShapeId;

    const shapeId = createShape(bodyId, def, sphere, c.b3_sphereShape, c.b3Transform_identity, c.b3Vec3_one, false);
    if (shapeId.index1 != 0) {
        if (unlockedWorld(bodyId.world0)) |world| {
            recCreate(world, "CreateSphereShape", shapeId, .{ .body = bodyId, .def = def.*, .sphere = sphere.?.* });
        }
    }
    return shapeId;
}

pub export fn b3CreateCapsuleShape(bodyId: c.b3BodyId, def: *const c.b3ShapeDef, capsule: ?*const c.b3Capsule) c.b3ShapeId {
    if (!checkInput(capsule != null and isValidCapsule(capsule.?), "capsule != NULL && b3IsValidCapsule( capsule )", "b3CreateCapsuleShape")) return c.b3_nullShapeId;
    const cap = capsule.?;

    const lengthSqr = c.b3DistanceSquared(cap.center1, cap.center2);
    var shapeId: c.b3ShapeId = undefined;
    if (lengthSqr <= linearSlop() * linearSlop()) {
        const sphere: c.b3Sphere = .{ .center = c.b3Lerp(cap.center1, cap.center2, 0.5), .radius = cap.radius };
        shapeId = createShape(bodyId, def, &sphere, c.b3_sphereShape, c.b3Transform_identity, c.b3Vec3_one, false);
    } else {
        shapeId = createShape(bodyId, def, cap, c.b3_capsuleShape, c.b3Transform_identity, c.b3Vec3_one, false);
    }
    if (shapeId.index1 != 0) {
        if (unlockedWorld(bodyId.world0)) |world| {
            recCreate(world, "CreateCapsuleShape", shapeId, .{ .body = bodyId, .def = def.*, .capsule = cap.* });
        }
    }
    return shapeId;
}

pub export fn b3CreateHullShape(bodyId: c.b3BodyId, def: *const c.b3ShapeDef, hull: ?*const c.b3HullData) c.b3ShapeId {
    const func = "b3CreateHullShape";
    if (!checkInput(hull != null, "hull != NULL", func)) return c.b3_nullShapeId;
    if (validation) base.assert(c.b3IsValidHull(hull));
    if (!checkInput(hull.?.version == c.B3_HULL_VERSION, "hull->version == B3_HULL_VERSION", func)) return c.b3_nullShapeId;
    if (!checkInput(hull.?.hash != 0, "hull->hash != 0", func)) return c.b3_nullShapeId;

    const shapeId = createShape(bodyId, def, hull, c.b3_hullShape, c.b3Transform_identity, c.b3Vec3_one, false);
    if (shapeId.index1 != 0) {
        if (unlockedWorld(bodyId.world0)) |world| if (world.recording != null) {
            const geometryId = c.b3RecInternHull(world.recording, hull);
            const createArgs: c.b3RecArgs_CreateHullShape = .{ .body = bodyId, .def = def.*, .geometryId = geometryId };
            c.b3RecWriteRet_CreateHullShape(world.recording, &createArgs, shapeId);
        };
    }
    return shapeId;
}

pub export fn b3CreateTransformedHullShape(bodyId: c.b3BodyId, def: *const c.b3ShapeDef, hull: ?*const c.b3HullData, transform: c.b3Transform, scale: c.b3Vec3) c.b3ShapeId {
    const func = "b3CreateTransformedHullShape";
    if (!checkInput(hull != null, "hull != NULL", func)) return c.b3_nullShapeId;
    if (validation) base.assert(c.b3IsValidHull(hull));
    if (!checkInput(hull.?.version == c.B3_HULL_VERSION, "hull->version == B3_HULL_VERSION", func)) return c.b3_nullShapeId;
    if (!checkInput(hull.?.hash != 0, "hull->hash != 0", func)) return c.b3_nullShapeId;
    if (!checkInput(c.b3IsValidTransform(transform), "b3IsValidTransform( transform )", func)) return c.b3_nullShapeId;
    if (!checkInput(c.b3IsValidVec3(scale), "b3IsValidVec3( scale )", func)) return c.b3_nullShapeId;

    const shapeId = createShape(bodyId, def, hull, c.b3_hullShape, transform, scale, true);
    if (shapeId.index1 != 0) {
        if (unlockedWorld(bodyId.world0)) |world| if (world.recording != null) {
            // The transform and scale are baked into fresh hull data at create time. Record the baked hull
            // as a plain hull shape so replay rebuilds identical geometry with no rebake, and the keyframe
            // registry, which interns the live baked hull, stays seeded.
            const shape = array.get(&world.shapes, shapeId.index1 - 1);
            const geometryId = c.b3RecInternHull(world.recording, shape.unnamed_0.hull);
            const createArgs: c.b3RecArgs_CreateHullShape = .{ .body = bodyId, .def = def.*, .geometryId = geometryId };
            c.b3RecWriteRet_CreateHullShape(world.recording, &createArgs, shapeId);
        };
    }
    return shapeId;
}

pub export fn b3CreateMeshShape(bodyId: c.b3BodyId, def: *const c.b3ShapeDef, mesh: ?*const c.b3MeshData, scale: c.b3Vec3) c.b3ShapeId {
    const func = "b3CreateMeshShape";
    if (!checkInput(mesh != null, "mesh != NULL", func)) return c.b3_nullShapeId;
    if (validation) base.assert(c.b3IsValidMesh(mesh));
    if (!checkInput(mesh.?.version == c.B3_MESH_VERSION, "mesh->version == B3_MESH_VERSION", func)) return c.b3_nullShapeId;
    if (!checkInput(mesh.?.hash != 0, "mesh->hash != 0", func)) return c.b3_nullShapeId;
    if (!checkInput(c.b3IsValidVec3(scale), "b3IsValidVec3( scale )", func)) return c.b3_nullShapeId;

    const shapeId = createShape(bodyId, def, mesh, c.b3_meshShape, c.b3Transform_identity, scale, true);
    if (shapeId.index1 != 0) {
        if (unlockedWorld(bodyId.world0)) |world| if (world.recording != null) {
            const geometryId = c.b3RecInternMesh(world.recording, mesh);
            const createArgs: c.b3RecArgs_CreateMeshShape = .{ .body = bodyId, .def = def.*, .geometryId = geometryId, .scale = scale };
            c.b3RecWriteRet_CreateMeshShape(world.recording, &createArgs, shapeId);
        };
    }
    return shapeId;
}

pub export fn b3CreateHeightFieldShape(bodyId: c.b3BodyId, def: *const c.b3ShapeDef, heightField: ?*const c.b3HeightFieldData) c.b3ShapeId {
    const func = "b3CreateHeightFieldShape";
    if (!checkInput(heightField != null, "heightField != NULL", func)) return c.b3_nullShapeId;
    if (!checkInput(heightField.?.version == c.B3_HEIGHT_FIELD_VERSION, "heightField->version == B3_HEIGHT_FIELD_VERSION", func)) return c.b3_nullShapeId;
    if (!checkInput(heightField.?.hash != 0, "heightField->hash != 0", func)) return c.b3_nullShapeId;

    const shapeId = createShape(bodyId, def, heightField, c.b3_heightShape, c.b3Transform_identity, c.b3Vec3_one, false);
    if (shapeId.index1 != 0) {
        if (unlockedWorld(bodyId.world0)) |world| if (world.recording != null) {
            const geometryId = c.b3RecInternHeightField(world.recording, heightField);
            const createArgs: c.b3RecArgs_CreateHeightFieldShape = .{ .body = bodyId, .def = def.*, .geometryId = geometryId };
            c.b3RecWriteRet_CreateHeightFieldShape(world.recording, &createArgs, shapeId);
        };
    }
    return shapeId;
}

pub export fn b3CreateBakedCompoundShape(bodyId: c.b3BodyId, def: *c.b3ShapeDef, compound: ?*const c.b3CompoundData) c.b3ShapeId {
    const func = "b3CreateBakedCompoundShape";
    if (!checkInput(compound != null, "compound != NULL", func)) return c.b3_nullShapeId;
    if (!checkInput(compound.?.version == c.B3_COMPOUND_VERSION, "compound->version == B3_COMPOUND_VERSION", func)) return c.b3_nullShapeId;

    const shapeId = createShape(bodyId, def, compound, c.b3_compoundShape, c.b3Transform_identity, c.b3Vec3_one, false);
    if (shapeId.index1 != 0) {
        if (unlockedWorld(bodyId.world0)) |world| if (world.recording != null) {
            const geometryId = c.b3RecInternCompound(world.recording, compound);
            const createArgs: c.b3RecArgs_CreateCompoundShape = .{ .body = bodyId, .def = def.*, .geometryId = geometryId };
            c.b3RecWriteRet_CreateCompoundShape(world.recording, &createArgs, shapeId);
        };
    }
    return shapeId;
}

/// Destroy a shape on a body. This doesn't need to be called when destroying a body.
fn destroyShapeInternal(world: *c.b3World, shape: *c.b3Shape, body: *c.b3Body, wakeBodies: bool) void {
    const shapeId = shape.id;

    if (shape.type == c.b3_compoundShape) {
        base.assert(world.compoundShapeCount > 0);
        world.compoundShapeCount -= 1;
    }

    // Remove the shape from the body's doubly linked list.
    if (shape.prevShapeId != c.B3_NULL_INDEX) {
        const prevShape = array.get(&world.shapes, shape.prevShapeId);
        prevShape.nextShapeId = shape.nextShapeId;
    }

    if (shape.nextShapeId != c.B3_NULL_INDEX) {
        const nextShape = array.get(&world.shapes, shape.nextShapeId);
        nextShape.prevShapeId = shape.prevShapeId;
    }

    if (shapeId == body.headShapeId) {
        body.headShapeId = shape.nextShapeId;
    }

    body.shapeCount -= 1;

    // Remove from broad-phase.
    b3DestroyShapeProxy(shape, &world.broadPhase);

    // Destroy any contacts associated with the shape.
    var contactKey = body.headContactKey;
    while (contactKey != c.B3_NULL_INDEX) {
        const contactId = contactKey >> 1;
        const edgeIndex = contactKey & 1;

        const contact = array.get(&world.contacts, contactId);
        contactKey = contact.edges[@intCast(edgeIndex)].nextKey;

        if (contact.shapeIdA == shapeId or contact.shapeIdB == shapeId) {
            c.b3DestroyContact(world, contact, wakeBodies);
        }
    }

    if (shape.sensorIndex != c.B3_NULL_INDEX) {
        const sensor = array.get(&world.sensors, shape.sensorIndex);
        var i: c_int = 0;
        while (i < sensor.overlaps2.count) : (i += 1) {
            const ref = array.get(&sensor.overlaps2, i);
            const event: c.b3SensorEndTouchEvent = .{
                .sensorShapeId = .{
                    .index1 = shapeId + 1,
                    .world0 = world.worldId,
                    .generation = shape.generation,
                },
                .visitorShapeId = .{
                    .index1 = ref.shapeId + 1,
                    .world0 = world.worldId,
                    .generation = ref.generation,
                },
            };

            array.push(&world.sensorEndEvents[@intCast(world.endEventArrayIndex)], event);
        }

        // Destroy sensor
        array.destroy(&sensor.hits);
        array.destroy(&sensor.overlaps1);
        array.destroy(&sensor.overlaps2);

        const movedIndex = array.removeSwap(&world.sensors, shape.sensorIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            // Fixup moved sensor
            const movedSensor = array.get(&world.sensors, shape.sensorIndex);
            const otherSensorShape = array.get(&world.shapes, movedSensor.shapeId);
            otherSensorShape.sensorIndex = shape.sensorIndex;
        }
    }

    // Destroy every shape member from b3Alloc
    b3DestroyShapeAllocations(world, shape);

    // Return shape to free list.
    c.b3FreeId(&world.shapeIdPool, shapeId);
    shape.id = c.B3_NULL_INDEX;

    c.b3ValidateSolverSets(world);
}

pub export fn b3DestroyShape(shapeId: c.b3ShapeId, updateBodyMass: bool) void {
    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "DestroyShape", .{ .shape = shapeId, .updateBodyMass = updateBodyMass });

    world.locked = true;

    const shape = getShape(world, shapeId);

    // need to wake bodies because this might be a static body
    const wakeBodies = true;

    const body = array.get(&world.bodies, shape.bodyId);
    destroyShapeInternal(world, shape, body, wakeBodies);

    if (updateBodyMass == true) {
        c.b3UpdateBodyMassData(world, body);
    }

    world.locked = false;
}

pub export fn b3ComputeShapeAABB(shape: *const c.b3Shape, transform: c.b3Transform) c.b3AABB {
    return switch (shape.type) {
        c.b3_capsuleShape => c.b3ComputeCapsuleAABB(&shape.unnamed_0.capsule, transform),
        c.b3_compoundShape => c.b3ComputeCompoundAABB(shape.unnamed_0.compound, transform),
        c.b3_heightShape => c.b3ComputeHeightFieldAABB(shape.unnamed_0.heightField, transform),
        c.b3_hullShape => c.b3ComputeHullAABB(shape.unnamed_0.hull, transform),
        c.b3_meshShape => c.b3ComputeMeshAABB(shape.unnamed_0.mesh.data, transform, shape.unnamed_0.mesh.scale),
        c.b3_sphereShape => c.b3ComputeSphereAABB(&shape.unnamed_0.sphere, transform),
        else => blk: {
            base.assert(false);
            break :blk .{ .lowerBound = transform.p, .upperBound = transform.p };
        },
    };
}

/// The float build's path (no BOX3D_DOUBLE_PRECISION).
pub export fn b3ComputeFatShapeAABB(shape: *const c.b3Shape, transform: c.b3WorldTransform, extra: f32) c.b3AABB {
    const r: c.b3Vec3 = .{ .x = extra, .y = extra, .z = extra };
    var aabb = b3ComputeShapeAABB(shape, transform);
    aabb.lowerBound = c.b3Sub(aabb.lowerBound, r);
    aabb.upperBound = c.b3Add(aabb.upperBound, r);
    return aabb;
}

pub export fn b3ComputeSweptShapeAABB(shape: *const c.b3Shape, sweep: *const c.b3Sweep, time: f32) c.b3AABB {
    base.assert(0.0 <= time and time <= 1.0);
    const xf1: c.b3Transform = .{ .p = c.b3Sub(sweep.c1, c.b3RotateVector(sweep.q1, sweep.localCenter)), .q = sweep.q1 };
    const xf2 = c.b3GetSweepTransform(sweep, time);

    return switch (shape.type) {
        c.b3_capsuleShape => c.b3ComputeSweptCapsuleAABB(&shape.unnamed_0.capsule, xf1, xf2),
        c.b3_hullShape => c.b3ComputeSweptHullAABB(shape.unnamed_0.hull, xf1, xf2),
        c.b3_sphereShape => c.b3ComputeSweptSphereAABB(&shape.unnamed_0.sphere, xf1, xf2),
        else => blk: {
            base.assert(false);
            break :blk .{ .lowerBound = xf1.p, .upperBound = xf1.p };
        },
    };
}

pub export fn b3GetShapeCentroid(shape: *const c.b3Shape) c.b3Vec3 {
    switch (shape.type) {
        c.b3_capsuleShape => return c.b3Lerp(shape.unnamed_0.capsule.center1, shape.unnamed_0.capsule.center2, 0.5),
        c.b3_compoundShape => {
            const aabb = c.b3ComputeCompoundAABB(shape.unnamed_0.compound, c.b3Transform_identity);
            return c.b3AABB_Center(aabb);
        },
        c.b3_sphereShape => return shape.unnamed_0.sphere.center,
        c.b3_hullShape => return shape.unnamed_0.hull.*.center,
        c.b3_meshShape => {
            const aabb = c.b3ComputeMeshAABB(shape.unnamed_0.mesh.data, c.b3Transform_identity, shape.unnamed_0.mesh.scale);
            return c.b3AABB_Center(aabb);
        },
        c.b3_heightShape => {
            const aabb = c.b3ComputeHeightFieldAABB(shape.unnamed_0.heightField, c.b3Transform_identity);
            return c.b3AABB_Center(aabb);
        },
        else => return c.b3Vec3_zero,
    }
}

pub export fn b3GetShapeArea(shape: *const c.b3Shape) f32 {
    // todo_erin fix these
    return switch (shape.type) {
        c.b3_capsuleShape => 2.0 * c.b3Length(c.b3Sub(shape.unnamed_0.capsule.center1, shape.unnamed_0.capsule.center2)) +
            2.0 * c.B3_PI * shape.unnamed_0.capsule.radius,
        c.b3_hullShape => shape.unnamed_0.hull.*.surfaceArea,
        c.b3_sphereShape => 2.0 * c.B3_PI * shape.unnamed_0.sphere.radius,
        else => 0.0,
    };
}

/// This projects the shape surface area onto a plane
pub export fn b3GetShapeProjectedArea(shape: *const c.b3Shape, planeNormal: c.b3Vec3) f32 {
    switch (shape.type) {
        c.b3_capsuleShape => {
            const radius = shape.unnamed_0.capsule.radius;
            const axis = c.b3Sub(shape.unnamed_0.capsule.center2, shape.unnamed_0.capsule.center1);
            const projectedLength = c.b3Length(c.b3Cross(axis, planeNormal));
            const cylinderArea = 2.0 * radius * projectedLength;
            const sphereArea = c.B3_PI * radius * radius;
            return sphereArea + cylinderArea;
        },
        c.b3_hullShape => return c.b3ComputeHullProjectedArea(shape.unnamed_0.hull, planeNormal),
        c.b3_sphereShape => return c.B3_PI * shape.unnamed_0.sphere.radius * shape.unnamed_0.sphere.radius,
        else => return 0.0,
    }
}

pub export fn b3ComputeShapeMass(shape: *const c.b3Shape) c.b3MassData {
    return switch (shape.type) {
        c.b3_capsuleShape => c.b3ComputeCapsuleMass(&shape.unnamed_0.capsule, shape.density),
        c.b3_hullShape => c.b3ComputeHullMass(shape.unnamed_0.hull, shape.density),
        c.b3_sphereShape => c.b3ComputeSphereMass(&shape.unnamed_0.sphere, shape.density),
        else => std.mem.zeroes(c.b3MassData),
    };
}

pub export fn b3ComputeShapeExtent(shape: *const c.b3Shape, localCenter: c.b3Vec3) c.b3ShapeExtent {
    var extent = std.mem.zeroes(c.b3ShapeExtent);

    switch (shape.type) {
        c.b3_capsuleShape => {
            const radius = shape.unnamed_0.capsule.radius;
            extent.minExtent = radius;
            const c1 = c.b3Sub(shape.unnamed_0.capsule.center1, localCenter);
            const c2 = c.b3Sub(shape.unnamed_0.capsule.center2, localCenter);
            const r: c.b3Vec3 = .{ .x = radius, .y = radius, .z = radius };
            extent.maxExtent = c.b3Add(c.b3Max(c.b3Abs(c1), c.b3Abs(c2)), r);
        },

        c.b3_compoundShape => {
            // This is shouldn't be needed but here for completeness
            const aabb = c.b3ComputeCompoundAABB(shape.unnamed_0.compound, c.b3Transform_identity);
            const r1 = c.b3Length(c.b3Sub(aabb.lowerBound, localCenter));
            const r2 = c.b3Length(c.b3Sub(aabb.upperBound, localCenter));
            extent.minExtent = c.b3MinFloat(r1, r2);
            const p = c.b3FarthestPointOnAABB(aabb, localCenter);
            extent.maxExtent = c.b3Abs(c.b3Sub(p, localCenter));
        },

        c.b3_sphereShape => {
            const radius = shape.unnamed_0.sphere.radius;
            extent.minExtent = radius;
            const h = c.b3Abs(c.b3Sub(shape.unnamed_0.sphere.center, localCenter));
            const r: c.b3Vec3 = .{ .x = radius, .y = radius, .z = radius };
            extent.maxExtent = c.b3Add(h, r);
        },

        c.b3_hullShape => extent = c.b3ComputeHullExtent(shape.unnamed_0.hull, localCenter),

        c.b3_meshShape => {
            // This is needed for kinematic mesh sleeping
            const aabb = c.b3ComputeMeshAABB(shape.unnamed_0.mesh.data, c.b3Transform_identity, shape.unnamed_0.mesh.scale);
            const r1 = c.b3Length(c.b3Sub(aabb.lowerBound, localCenter));
            const r2 = c.b3Length(c.b3Sub(aabb.upperBound, localCenter));
            extent.minExtent = c.b3MinFloat(r1, r2);
            const p = c.b3FarthestPointOnAABB(aabb, localCenter);
            extent.maxExtent = c.b3Abs(c.b3Sub(p, localCenter));
        },

        else => {},
    }

    return extent;
}

pub export fn b3ComputeShapeMinExtent(shape: *const c.b3Shape, localCenter: c.b3Vec3) f32 {
    return switch (shape.type) {
        c.b3_capsuleShape => shape.unnamed_0.capsule.radius,
        c.b3_sphereShape => shape.unnamed_0.sphere.radius,
        c.b3_hullShape => shape.unnamed_0.hull.*.innerRadius,
        else => b3ComputeShapeExtent(shape, localCenter).minExtent,
    };
}

pub export fn b3RayCastShape(shape: *const c.b3Shape, transform: c.b3Transform, input: *const c.b3RayCastInput) c.b3CastOutput {
    var localInput = input.*;
    localInput.origin = c.b3InvTransformPoint(transform, input.origin);
    localInput.translation = c.b3InvRotateVector(transform.q, input.translation);

    var output = std.mem.zeroes(c.b3CastOutput);
    switch (shape.type) {
        c.b3_capsuleShape => output = c.b3RayCastCapsule(&shape.unnamed_0.capsule, &localInput),
        c.b3_compoundShape => output = c.b3RayCastCompound(shape.unnamed_0.compound, &localInput),
        c.b3_sphereShape => output = c.b3RayCastSphere(&shape.unnamed_0.sphere, &localInput),
        c.b3_hullShape => output = c.b3RayCastHull(shape.unnamed_0.hull, &localInput),
        c.b3_meshShape => output = c.b3RayCastMesh(&shape.unnamed_0.mesh, &localInput),
        c.b3_heightShape => output = c.b3RayCastHeightField(shape.unnamed_0.heightField, &localInput),
        else => return output,
    }

    output.point = c.b3TransformPoint(transform, output.point);
    output.normal = c.b3RotateVector(transform.q, output.normal);
    return output;
}

pub export fn b3ShapeCastShape(shape: *const c.b3Shape, transform: c.b3Transform, input: *const c.b3ShapeCastInput) c.b3CastOutput {
    var localInput = input.*;
    var localPoints: [c.B3_MAX_SHAPE_CAST_POINTS]c.b3Vec3 = undefined;

    localInput.proxy.count = c.b3MinInt(input.proxy.count, c.B3_MAX_SHAPE_CAST_POINTS);
    var i: c_int = 0;
    while (i < localInput.proxy.count) : (i += 1) {
        localPoints[@intCast(i)] = c.b3InvTransformPoint(transform, input.proxy.points[@intCast(i)]);
    }

    localInput.proxy.points = &localPoints;
    localInput.translation = c.b3InvRotateVector(transform.q, input.translation);

    var output = std.mem.zeroes(c.b3CastOutput);
    switch (shape.type) {
        c.b3_capsuleShape => output = c.b3ShapeCastCapsule(&shape.unnamed_0.capsule, &localInput),
        c.b3_compoundShape => output = c.b3ShapeCastCompound(shape.unnamed_0.compound, &localInput),
        c.b3_heightShape => output = c.b3ShapeCastHeightField(shape.unnamed_0.heightField, &localInput),
        c.b3_hullShape => output = c.b3ShapeCastHull(shape.unnamed_0.hull, &localInput),
        c.b3_meshShape => output = c.b3ShapeCastMesh(&shape.unnamed_0.mesh, &localInput),
        c.b3_sphereShape => output = c.b3ShapeCastSphere(&shape.unnamed_0.sphere, &localInput),
        else => return output,
    }

    output.point = c.b3TransformPoint(transform, output.point);
    output.normal = c.b3RotateVector(transform.q, output.normal);
    return output;
}

pub export fn b3OverlapShape(shape: *const c.b3Shape, transform: c.b3Transform, proxy: *const c.b3ShapeProxy) bool {
    return switch (shape.type) {
        c.b3_capsuleShape => c.b3OverlapCapsule(&shape.unnamed_0.capsule, transform, proxy),
        c.b3_compoundShape => c.b3OverlapCompound(shape.unnamed_0.compound, transform, proxy),
        c.b3_heightShape => c.b3OverlapHeightField(shape.unnamed_0.heightField, transform, proxy),
        c.b3_hullShape => c.b3OverlapHull(shape.unnamed_0.hull, transform, proxy),
        c.b3_meshShape => c.b3OverlapMesh(&shape.unnamed_0.mesh, transform, proxy),
        c.b3_sphereShape => c.b3OverlapSphere(&shape.unnamed_0.sphere, transform, proxy),
        else => blk: {
            base.assert(false);
            break :blk false;
        },
    };
}

pub export fn b3CollideMover(planes: [*c]c.b3PlaneResult, planeCapacity: c_int, shape: *const c.b3Shape, transform: c.b3Transform, mover: *const c.b3Capsule) c_int {
    if (planeCapacity == 0) {
        return 0;
    }

    const localMover: c.b3Capsule = .{
        .center1 = c.b3InvTransformPoint(transform, mover.center1),
        .center2 = c.b3InvTransformPoint(transform, mover.center2),
        .radius = mover.radius,
    };

    var planeCount: c_int = 0;
    switch (shape.type) {
        c.b3_capsuleShape => planeCount = c.b3CollideMoverAndCapsule(planes, &shape.unnamed_0.capsule, &localMover),
        c.b3_compoundShape => planeCount = c.b3CollideMoverAndCompound(planes, planeCapacity, shape.unnamed_0.compound, &localMover),
        c.b3_sphereShape => planeCount = c.b3CollideMoverAndSphere(planes, &shape.unnamed_0.sphere, &localMover),
        c.b3_hullShape => planeCount = c.b3CollideMoverAndHull(planes, shape.unnamed_0.hull, &localMover),
        c.b3_meshShape => planeCount = c.b3CollideMoverAndMesh(planes, planeCapacity, &shape.unnamed_0.mesh, &localMover),
        c.b3_heightShape => planeCount = c.b3CollideMoverAndHeightField(planes, planeCapacity, shape.unnamed_0.heightField, &localMover),
        else => base.assert(false),
    }

    var i: c_int = 0;
    while (i < planeCount) : (i += 1) {
        const plane: *c.b3PlaneResult = planes + @as(usize, @intCast(i));
        plane.plane.normal = c.b3RotateVector(transform.q, plane.plane.normal);
        plane.point = c.b3TransformPoint(transform, plane.point);
        plane.materialIndex = c.b3ClampInt(plane.materialIndex, 0, shape.materialCount - 1);
    }

    return planeCount;
}

pub export fn b3CreateShapeProxy(world: *c.b3World, shape: *c.b3Shape, @"type": c.b3BodyType, transform: c.b3WorldTransform, forcePairCreation: bool) void {
    base.assert(shape.proxyKey == c.B3_NULL_INDEX);

    const fatAABB = array.get(&world.fatAABBs, shape.id);
    updateShapeAABBs(shape, fatAABB, transform, @"type");

    // Create proxies in the broad-phase.
    shape.proxyKey = c.b3BroadPhase_CreateProxy(&world.broadPhase, @"type", fatAABB.*, shape.filter.categoryBits, shape.id, forcePairCreation);
    base.assert(proxyTypeOf(shape.proxyKey) < c.b3_bodyTypeCount);
}

pub export fn b3DestroyShapeProxy(shape: *c.b3Shape, bp: *c.b3BroadPhase) void {
    if (shape.proxyKey != c.B3_NULL_INDEX) {
        c.b3BroadPhase_DestroyProxy(bp, shape.proxyKey);
        shape.proxyKey = c.B3_NULL_INDEX;
    }
}

fn destroyShapeAllocationForShapeChange(world: *c.b3World, shape: *c.b3Shape) void {
    switch (shape.type) {
        c.b3_hullShape => {
            c.b3RemoveHullFromDatabase(world, shape.unnamed_0.hull);
            shape.unnamed_0.hull = null;
        },
        else => {},
    }

    if (shape.userShape != null) {
        world.destroyDebugShape.?(shape.userShape, world.userDebugShapeContext);
        shape.userShape = null;
    }
}

pub export fn b3DestroyShapeAllocations(world: *c.b3World, shape: *c.b3Shape) void {
    destroyShapeAllocationForShapeChange(world, shape);

    if (shape.materials != null) {
        base.assert(shape.materialCount > 0);
        c.b3Free(shape.materials, materialBytes(shape.materialCount));
        shape.materials = null;
        shape.materialCount = 0;
    }

    // Name is stored inline. Sensor data is destroyed elsewhere
}

pub export fn b3MakeShapeProxy(shape: *const c.b3Shape) c.b3ShapeProxy {
    switch (shape.type) {
        c.b3_capsuleShape => return .{ .points = &shape.unnamed_0.capsule.center1, .count = 2, .radius = shape.unnamed_0.capsule.radius },
        c.b3_sphereShape => return .{ .points = &shape.unnamed_0.sphere.center, .count = 1, .radius = shape.unnamed_0.sphere.radius },
        c.b3_hullShape => {
            const hull = shape.unnamed_0.hull;
            const points = c.b3GetHullPoints(hull);
            return .{ .points = points, .count = hull.*.vertexCount, .radius = 0.0 };
        },
        else => {
            base.assert(false);
            return std.mem.zeroes(c.b3ShapeProxy);
        },
    }
}

pub export fn b3MakeLocalProxy(proxy: *const c.b3ShapeProxy, transform: c.b3Transform, buffer: [*c]c.b3Vec3) c.b3ShapeProxy {
    const invTransform = c.b3InvertTransform(transform);
    const R = c.b3MakeMatrixFromQuat(invTransform.q);

    const count = c.b3MinInt(proxy.count, c.B3_MAX_SHAPE_CAST_POINTS);
    var i: c_int = 0;
    while (i < count) : (i += 1) {
        buffer[@intCast(i)] = c.b3Add(c.b3MulMV(R, proxy.points[@intCast(i)]), invTransform.p);
    }

    return .{
        .points = buffer,
        .count = count,
        .radius = proxy.radius,
    };
}

pub export fn b3ComputeProxyAABB(proxy: *const c.b3ShapeProxy) c.b3AABB {
    const points = proxy.points;
    var aabb: c.b3AABB = .{
        .lowerBound = points[0],
        .upperBound = points[0],
    };

    var i: c_int = 1;
    while (i < proxy.count) : (i += 1) {
        aabb.lowerBound = c.b3Min(aabb.lowerBound, points[@intCast(i)]);
        aabb.upperBound = c.b3Max(aabb.upperBound, points[@intCast(i)]);
    }

    const r: c.b3Vec3 = .{ .x = proxy.radius, .y = proxy.radius, .z = proxy.radius };
    aabb.lowerBound = c.b3Sub(aabb.lowerBound, r);
    aabb.upperBound = c.b3Add(aabb.upperBound, r);
    return aabb;
}

pub export fn b3Shape_GetBody(shapeId: c.b3ShapeId) c.b3BodyId {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return c.b3MakeBodyId(world, shape.bodyId);
}

pub export fn b3Shape_GetWorld(shapeId: c.b3ShapeId) c.b3WorldId {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    return .{ .index1 = shapeId.world0 +% 1, .generation = world.generation };
}

pub export fn b3Shape_SetUserData(shapeId: c.b3ShapeId, userData: ?*anyopaque) void {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    shape.userData = userData;
}

pub export fn b3Shape_GetUserData(shapeId: c.b3ShapeId) ?*anyopaque {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shape.userData;
}

pub export fn b3Shape_SetName(shapeId: c.b3ShapeId, name: [*c]const u8) void {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);

    rec(world, "ShapeSetName", .{ .shape = shapeId, .name = name });

    const shape = getShape(world, shapeId);
    shape.nameId = c.b3AddName(&world.names, name);
}

pub export fn b3Shape_GetName(shapeId: c.b3ShapeId) [*c]const u8 {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return c.b3FindNameWithDefault(&world.names, shape.nameId, "");
}

pub export fn b3Shape_IsSensor(shapeId: c.b3ShapeId) bool {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shape.sensorIndex != c.B3_NULL_INDEX;
}

// todo no tests
pub export fn b3Shape_RayCast(shapeId: c.b3ShapeId, origin: c.b3Pos, translation: c.b3Vec3) c.b3WorldCastOutput {
    const func = "b3Shape_RayCast";
    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", func)) return std.mem.zeroes(c.b3WorldCastOutput);
    if (!checkInput(c.b3IsValidVec3(translation), "b3IsValidVec3( translation )", func)) return std.mem.zeroes(c.b3WorldCastOutput);

    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);

    // Re-center on the origin so the cast runs in float precision far from the world origin
    const transform = c.b3ToRelativeTransform(c.b3GetBodyTransform(world, shape.bodyId), origin);

    // The ray starts at the origin, so its origin in the re-centered frame is zero
    const input: c.b3RayCastInput = .{ .origin = c.b3Vec3_zero, .translation = translation, .maxFraction = 1.0 };

    // Lift the re-centered float result back to a world position
    const local = b3RayCastShape(shape, transform, &input);
    var output: c.b3WorldCastOutput = undefined;
    output.normal = local.normal;
    output.point = c.b3OffsetPos(origin, local.point);
    output.fraction = local.fraction;
    output.iterations = local.iterations;
    output.triangleIndex = local.triangleIndex;
    output.childIndex = local.childIndex;
    output.materialIndex = local.materialIndex;
    output.hit = local.hit;

    return output;
}

pub export fn b3Shape_SetDensity(shapeId: c.b3ShapeId, density: f32, updateBodyMass: bool) void {
    if (!checkInput(c.b3IsValidFloat(density) and density >= 0.0, "b3IsValidFloat( density ) && density >= 0.0f", "b3Shape_SetDensity")) return;

    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeSetDensity", .{ .shape = shapeId, .density = density, .updateBodyMass = updateBodyMass });

    const shape = getShape(world, shapeId);
    if (density == shape.density) {
        // early return to avoid expensive function
        return;
    }

    shape.density = density;

    if (updateBodyMass == true) {
        const body = array.get(&world.bodies, shape.bodyId);
        c.b3UpdateBodyMassData(world, body);
    }
}

pub export fn b3Shape_GetDensity(shapeId: c.b3ShapeId) f32 {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shape.density;
}

fn invalidateContactRecycling(world: *c.b3World, shape: *c.b3Shape) void {
    const body = array.get(&world.bodies, shape.bodyId);
    var edgeKey = body.headContactKey;
    while (edgeKey != c.B3_NULL_INDEX) {
        const contactId = edgeKey >> 1;
        const edgeIndex = edgeKey & 1;

        const contact = array.get(&world.contacts, contactId);
        if (contact.shapeIdA == shape.id or contact.shapeIdB == shape.id) {
            contact.flags &= ~bits(c.b3_relativeTransformValid);
        }

        edgeKey = contact.edges[@intCast(edgeIndex)].nextKey;
    }
}

pub export fn b3Shape_SetFriction(shapeId: c.b3ShapeId, friction: f32) void {
    if (!checkInput(c.b3IsValidFloat(friction) and friction >= 0.0, "b3IsValidFloat( friction ) && friction >= 0.0f", "b3Shape_SetFriction")) return;
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    rec(world, "ShapeSetFriction", .{ .shape = shapeId, .friction = friction });
    const shape = getShape(world, shapeId);
    base.assert(shape.type != c.b3_compoundShape);
    shapeMaterials(shape)[0].friction = friction;
    invalidateContactRecycling(world, shape);
}

pub export fn b3Shape_GetFriction(shapeId: c.b3ShapeId) f32 {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shapeMaterials(shape)[0].friction;
}

pub export fn b3Shape_SetRestitution(shapeId: c.b3ShapeId, restitution: f32) void {
    if (!checkInput(c.b3IsValidFloat(restitution) and restitution >= 0.0, "b3IsValidFloat( restitution ) && restitution >= 0.0f", "b3Shape_SetRestitution")) return;
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    rec(world, "ShapeSetRestitution", .{ .shape = shapeId, .restitution = restitution });
    const shape = getShape(world, shapeId);
    base.assert(shape.type != c.b3_compoundShape);
    shapeMaterials(shape)[0].restitution = restitution;
    invalidateContactRecycling(world, shape);
}

pub export fn b3Shape_GetRestitution(shapeId: c.b3ShapeId) f32 {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shapeMaterials(shape)[0].restitution;
}

pub export fn b3Shape_SetSurfaceMaterial(shapeId: c.b3ShapeId, surfaceMaterial: c.b3SurfaceMaterial) void {
    if (!checkInput(isValidMaterial(&surfaceMaterial), "b3IsValidMaterial( &surfaceMaterial )", "b3Shape_SetSurfaceMaterial")) return;

    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    rec(world, "ShapeSetSurfaceMaterial", .{ .shape = shapeId, .material = surfaceMaterial });
    const shape = getShape(world, shapeId);
    base.assert(shape.type != c.b3_compoundShape);
    shapeMaterials(shape)[0] = surfaceMaterial;
    invalidateContactRecycling(world, shape);
}

pub export fn b3Shape_GetSurfaceMaterial(shapeId: c.b3ShapeId) c.b3SurfaceMaterial {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shapeMaterials(shape)[0];
}

pub export fn b3Shape_GetMeshMaterialCount(shapeId: c.b3ShapeId) c_int {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shape.materialCount;
}

pub export fn b3Shape_SetMeshMaterial(shapeId: c.b3ShapeId, surfaceMaterial: c.b3SurfaceMaterial, index: c_int) void {
    if (!checkInput(isValidMaterial(&surfaceMaterial), "b3IsValidMaterial( &surfaceMaterial )", "b3Shape_SetMeshMaterial")) return;

    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);

    base.assert(0 <= index and index < shape.materialCount);
    base.assert(shape.type != c.b3_compoundShape);

    rec(world, "ShapeSetMeshMaterial", .{ .shape = shapeId, .material = surfaceMaterial, .index = index });
    shapeMaterials(shape)[@intCast(index)] = surfaceMaterial;
    invalidateContactRecycling(world, shape);
}

pub export fn b3Shape_GetMeshSurfaceMaterial(shapeId: c.b3ShapeId, index: c_int) c.b3SurfaceMaterial {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    base.assert(0 <= index and index < shape.materialCount);
    return shapeMaterials(shape)[@intCast(index)];
}

pub export fn b3Shape_GetFilter(shapeId: c.b3ShapeId) c.b3Filter {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shape.filter;
}

fn resetProxy(world: *c.b3World, shape: *c.b3Shape, wakeBodies: bool, destroyProxy: bool) void {
    const body = array.get(&world.bodies, shape.bodyId);

    const shapeId = shape.id;

    // destroy all contacts associated with this shape
    var contactKey = body.headContactKey;
    while (contactKey != c.B3_NULL_INDEX) {
        const contactId = contactKey >> 1;
        const edgeIndex = contactKey & 1;

        const contact = array.get(&world.contacts, contactId);
        contactKey = contact.edges[@intCast(edgeIndex)].nextKey;

        if (contact.shapeIdA == shapeId or contact.shapeIdB == shapeId) {
            c.b3DestroyContact(world, contact, wakeBodies);
        }
    }

    const transform = c.b3GetBodyTransformQuick(world, body);
    if (shape.proxyKey != c.B3_NULL_INDEX) {
        const proxyType = proxyTypeOf(shape.proxyKey);
        const fatAABB = array.get(&world.fatAABBs, shapeId);
        updateShapeAABBs(shape, fatAABB, transform, proxyType);

        if (destroyProxy) {
            c.b3BroadPhase_DestroyProxy(&world.broadPhase, shape.proxyKey);

            const forcePairCreation = true;
            shape.proxyKey = c.b3BroadPhase_CreateProxy(&world.broadPhase, proxyType, fatAABB.*, shape.filter.categoryBits, shapeId, forcePairCreation);
        } else {
            c.b3BroadPhase_MoveProxy(&world.broadPhase, shape.proxyKey, fatAABB.*);
        }
    } else {
        const proxyType = body.type;
        updateShapeAABBs(shape, array.get(&world.fatAABBs, shapeId), transform, proxyType);
    }

    c.b3ValidateSolverSets(world);
}

pub export fn b3Shape_SetFilter(shapeId: c.b3ShapeId, filter: c.b3Filter, invokeContacts: bool) void {
    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeSetFilter", .{ .shape = shapeId, .filter = filter, .invokeContacts = invokeContacts });

    const shape = getShape(world, shapeId);
    if (filter.maskBits == shape.filter.maskBits and filter.categoryBits == shape.filter.categoryBits and
        filter.groupIndex == shape.filter.groupIndex)
    {
        return;
    }

    shape.filter = filter;

    if (invokeContacts) {
        world.locked = true;
        const wakeBodies = true;

        // If the category bits change, I need to destroy the proxy because it affects the tree sorting.
        // As in the C: compared after the assignment above, so this is always true.
        const destroyProxy = filter.categoryBits == shape.filter.categoryBits;

        // need to wake bodies because a filter change may destroy contacts
        resetProxy(world, shape, wakeBodies, destroyProxy);
        world.locked = false;
    }

    // note: this does not immediately update sensor overlaps. Instead sensor
    // overlaps are updated the next time step
}

/// `flag ? flags | bit : flags & ~bit`
fn setFlag(flags: u8, flag: bool, bit: c_int) u8 {
    return if (flag) flags | flag8(bit) else flags & ~flag8(bit);
}

pub export fn b3Shape_EnableSensorEvents(shapeId: c.b3ShapeId, flag: bool) void {
    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeEnableSensorEvents", .{ .shape = shapeId, .flag = flag });

    const shape = getShape(world, shapeId);
    shape.flags = setFlag(shape.flags, flag, c.b3_enableSensorEvents);
}

pub export fn b3Shape_AreSensorEventsEnabled(shapeId: c.b3ShapeId) bool {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return (shape.flags & flag8(c.b3_enableSensorEvents)) != 0;
}

pub export fn b3Shape_EnableContactEvents(shapeId: c.b3ShapeId, flag: bool) void {
    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeEnableContactEvents", .{ .shape = shapeId, .flag = flag });

    const shape = getShape(world, shapeId);
    shape.flags = setFlag(shape.flags, flag, c.b3_enableContactEvents);
}

pub export fn b3Shape_AreContactEventsEnabled(shapeId: c.b3ShapeId) bool {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return (shape.flags & flag8(c.b3_enableContactEvents)) != 0;
}

pub export fn b3Shape_EnablePreSolveEvents(shapeId: c.b3ShapeId, flag: bool) void {
    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeEnablePreSolveEvents", .{ .shape = shapeId, .flag = flag });

    const shape = getShape(world, shapeId);
    shape.flags = setFlag(shape.flags, flag, c.b3_enablePreSolveEvents);
}

pub export fn b3Shape_ArePreSolveEventsEnabled(shapeId: c.b3ShapeId) bool {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return (shape.flags & flag8(c.b3_enablePreSolveEvents)) != 0;
}

pub export fn b3Shape_EnableHitEvents(shapeId: c.b3ShapeId, flag: bool) void {
    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeEnableHitEvents", .{ .shape = shapeId, .flag = flag });

    const shape = getShape(world, shapeId);
    shape.flags = setFlag(shape.flags, flag, c.b3_enableHitEvents);
    invalidateContactRecycling(world, shape);
}

pub export fn b3Shape_AreHitEventsEnabled(shapeId: c.b3ShapeId) bool {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return (shape.flags & flag8(c.b3_enableHitEvents)) != 0;
}

pub export fn b3Shape_GetType(shapeId: c.b3ShapeId) c.b3ShapeType {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    return shape.type;
}

pub export fn b3Shape_GetSphere(shapeId: c.b3ShapeId) c.b3Sphere {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    base.assert(shape.type == c.b3_sphereShape);
    return shape.unnamed_0.sphere;
}

pub export fn b3Shape_GetCapsule(shapeId: c.b3ShapeId) c.b3Capsule {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    base.assert(shape.type == c.b3_capsuleShape);
    return shape.unnamed_0.capsule;
}

pub export fn b3Shape_GetHull(shapeId: c.b3ShapeId) [*c]const c.b3HullData {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    base.assert(shape.type == c.b3_hullShape);
    return shape.unnamed_0.hull;
}

pub export fn b3Shape_GetMesh(shapeId: c.b3ShapeId) c.b3Mesh {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    base.assert(shape.type == c.b3_meshShape);
    return shape.unnamed_0.mesh;
}

pub export fn b3Shape_GetHeightField(shapeId: c.b3ShapeId) [*c]const c.b3HeightFieldData {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    base.assert(shape.type == c.b3_heightShape);
    return shape.unnamed_0.heightField;
}

pub export fn b3Shape_GetCompound(shapeId: c.b3ShapeId) [*c]const c.b3CompoundData {
    const world: *c.b3World = c.b3GetWorld(shapeId.world0);
    const shape = getShape(world, shapeId);
    base.assert(shape.type == c.b3_compoundShape);
    return shape.unnamed_0.compound;
}

pub export fn b3Shape_SetSphere(shapeId: c.b3ShapeId, sphere: ?*const c.b3Sphere) void {
    if (!checkInput(sphere != null and isValidSphere(sphere.?), "sphere != NULL && b3IsValidSphere( sphere )", "b3Shape_SetSphere")) return;

    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeSetSphere", .{ .shape = shapeId, .sphere = sphere.?.* });

    world.locked = true;

    const shape = getShape(world, shapeId);

    destroyShapeAllocationForShapeChange(world, shape);

    shape.unnamed_0.sphere = sphere.?.*;
    shape.type = c.b3_sphereShape;
    shape.localCentroid = b3GetShapeCentroid(shape);
    shape.aabbMargin = computeShapeMargin(shape);

    // need to wake bodies so they can react to the shape change
    const wakeBodies = true;
    const destroyProxy = true;
    resetProxy(world, shape, wakeBodies, destroyProxy);

    world.locked = false;
}

pub export fn b3Shape_SetCapsule(shapeId: c.b3ShapeId, capsule: ?*const c.b3Capsule) void {
    if (!checkInput(capsule != null and isValidCapsule(capsule.?), "capsule != NULL && b3IsValidCapsule( capsule )", "b3Shape_SetCapsule")) return;

    const world = unlockedWorld(shapeId.world0) orelse return;

    rec(world, "ShapeSetCapsule", .{ .shape = shapeId, .capsule = capsule.?.* });

    world.locked = true;

    const shape = getShape(world, shapeId);

    destroyShapeAllocationForShapeChange(world, shape);

    shape.unnamed_0.capsule = capsule.?.*;
    shape.type = c.b3_capsuleShape;
    shape.localCentroid = b3GetShapeCentroid(shape);
    shape.aabbMargin = computeShapeMargin(shape);

    // need to wake bodies so they can react to the shape change
    const wakeBodies = true;
    const destroyProxy = true;
    resetProxy(world, shape, wakeBodies, destroyProxy);

    world.locked = false;
}

pub export fn b3Shape_SetHull(shapeId: c.b3ShapeId, hull: ?*const c.b3HullData) void {
    const func = "b3Shape_SetHull";
    if (!checkInput(hull != null, "hull != NULL", func)) return;
    if (validation) base.assert(c.b3IsValidHull(hull));
    if (!checkInput(hull.?.hash != 0, "hull->hash != 0", func)) return;

    const world = unlockedWorld(shapeId.world0) orelse return;

    world.locked = true;

    const shape = getShape(world, shapeId);

    // Acquire the new hull before releasing the old so the input may safely alias
    // the shape's current shared data.
    const data = c.b3AddHullToDatabase(world, hull);

    // Same shared hull, avoid destroying contacts and recreating the proxy
    if (shape.type == c.b3_hullShape and data == shape.unnamed_0.hull) {
        c.b3RemoveHullFromDatabase(world, data);
        world.locked = false;
        return;
    }

    if (world.recording != null) {
        // Intern the shared hull.
        const geometryId = c.b3RecInternHull(world.recording, data);
        const setArgs: c.b3RecArgs_ShapeSetHull = .{ .shape = shapeId, .geometryId = geometryId };
        c.b3RecWrite_ShapeSetHull(world.recording, &setArgs);
    }

    destroyShapeAllocationForShapeChange(world, shape);

    shape.unnamed_0.hull = data;
    shape.type = c.b3_hullShape;
    shape.localCentroid = b3GetShapeCentroid(shape);
    shape.aabbMargin = computeShapeMargin(shape);

    // need to wake bodies so they can react to the shape change
    const wakeBodies = true;
    const destroyProxy = true;
    resetProxy(world, shape, wakeBodies, destroyProxy);

    world.locked = false;
}

pub export fn b3Shape_SetMesh(shapeId: c.b3ShapeId, meshData: ?*const c.b3MeshData, scale: c.b3Vec3) void {
    const func = "b3Shape_SetMesh";
    if (!checkInput(c.b3IsValidVec3(scale), "b3IsValidVec3( scale )", func)) return;
    if (!checkInput(meshData != null and c.b3IsValidMesh(meshData), "meshData != NULL && b3IsValidMesh( meshData )", func)) return;

    const world = unlockedWorld(shapeId.world0) orelse return;

    world.locked = true;

    if (world.recording != null) {
        const geometryId = c.b3RecInternMesh(world.recording, meshData);
        const setArgs: c.b3RecArgs_ShapeSetMesh = .{ .shape = shapeId, .geometryId = geometryId, .scale = scale };
        c.b3RecWrite_ShapeSetMesh(world.recording, &setArgs);
    }

    const shape = getShape(world, shapeId);

    destroyShapeAllocationForShapeChange(world, shape);

    shape.unnamed_0.mesh.data = meshData;
    shape.unnamed_0.mesh.scale = c.b3SafeScale(scale);
    shape.type = c.b3_meshShape;
    shape.localCentroid = b3GetShapeCentroid(shape);
    shape.aabbMargin = computeShapeMargin(shape);

    // need to wake bodies so they can react to the shape change
    const wakeBodies = true;
    const destroyProxy = true;
    resetProxy(world, shape, wakeBodies, destroyProxy);

    world.locked = false;
}

pub export fn b3Shape_GetContactCapacity(shapeId: c.b3ShapeId) c_int {
    const world = unlockedWorld(shapeId.world0) orelse return 0;

    const shape = getShape(world, shapeId);
    if (shape.sensorIndex != c.B3_NULL_INDEX) {
        return 0;
    }

    const body = array.get(&world.bodies, shape.bodyId);

    // Conservative and fast
    return body.contactCount;
}

pub export fn b3Shape_GetContactData(shapeId: c.b3ShapeId, contactData: [*c]c.b3ContactData, capacity: c_int) c_int {
    const world = unlockedWorld(shapeId.world0) orelse return 0;

    const shape = getShape(world, shapeId);
    if (shape.sensorIndex != c.B3_NULL_INDEX) {
        return 0;
    }

    const body = array.get(&world.bodies, shape.bodyId);
    var contactKey = body.headContactKey;
    var index: c_int = 0;
    while (contactKey != c.B3_NULL_INDEX and index < capacity) {
        const contactId = contactKey >> 1;
        const edgeIndex = contactKey & 1;

        const contact = array.get(&world.contacts, contactId);

        // Does contact involve this shape and is it touching?
        if ((contact.shapeIdA == shapeId.index1 - 1 or contact.shapeIdB == shapeId.index1 - 1) and
            (contact.flags & bits(c.b3_contactTouchingFlag)) != 0)
        {
            const shapeA = array.get(&world.shapes, contact.shapeIdA);
            const shapeB = array.get(&world.shapes, contact.shapeIdB);

            const data: *c.b3ContactData = contactData + @as(usize, @intCast(index));
            data.contactId = .{ .index1 = contact.contactId + 1, .world0 = shapeId.world0, .padding = 0, .generation = contact.generation };
            data.shapeIdA = .{ .index1 = shapeA.id + 1, .world0 = shapeId.world0, .generation = shapeA.generation };
            data.shapeIdB = .{ .index1 = shapeB.id + 1, .world0 = shapeId.world0, .generation = shapeB.generation };
            data.manifolds = contact.manifolds;
            data.manifoldCount = contact.manifoldCount;
            index += 1;
        }

        contactKey = contact.edges[@intCast(edgeIndex)].nextKey;
    }

    base.assert(index <= capacity);

    return index;
}

pub export fn b3Shape_GetSensorCapacity(shapeId: c.b3ShapeId) c_int {
    const world = unlockedWorld(shapeId.world0) orelse return 0;

    const shape = getShape(world, shapeId);
    if (shape.sensorIndex == c.B3_NULL_INDEX) {
        return 0;
    }

    const sensor = array.get(&world.sensors, shape.sensorIndex);
    return sensor.overlaps2.count;
}

pub export fn b3Shape_GetSensorData(shapeId: c.b3ShapeId, visitorIds: [*c]c.b3ShapeId, capacity: c_int) c_int {
    const world = unlockedWorld(shapeId.world0) orelse return 0;

    const shape = getShape(world, shapeId);
    if (shape.sensorIndex == c.B3_NULL_INDEX) {
        return 0;
    }

    const sensor = array.get(&world.sensors, shape.sensorIndex);

    const count = c.b3MinInt(sensor.overlaps2.count, capacity);
    const refs = sensor.overlaps2.data;
    var i: c_int = 0;
    while (i < count) : (i += 1) {
        const ref = refs[@intCast(i)];
        visitorIds[@intCast(i)] = .{
            .index1 = ref.shapeId + 1,
            .world0 = shapeId.world0,
            .generation = ref.generation,
        };
    }

    return count;
}

pub export fn b3Shape_GetAABB(shapeId: c.b3ShapeId) c.b3AABB {
    const world = getWorld(shapeId.world0) orelse return std.mem.zeroes(c.b3AABB);

    const shape = getShape(world, shapeId);
    return shape.aabb;
}

pub export fn b3Shape_ComputeMassData(shapeId: c.b3ShapeId) c.b3MassData {
    const world = getWorld(shapeId.world0) orelse return std.mem.zeroes(c.b3MassData);

    const shape = getShape(world, shapeId);
    return b3ComputeShapeMass(shape);
}

pub export fn b3Shape_GetClosestPoint(shapeId: c.b3ShapeId, target: c.b3Vec3) c.b3Vec3 {
    const world = getWorld(shapeId.world0) orelse return c.b3Vec3_zero;

    const shape = getShape(world, shapeId);
    const body = array.get(&world.bodies, shape.bodyId);
    // Low level closest point query is a documented float carve-out far from the origin
    const transform = c.b3ToRelativeTransform(c.b3GetBodyTransformQuick(world, body), c.b3Pos_zero);

    const input: c.b3DistanceInput = .{
        .proxyA = b3MakeShapeProxy(shape),
        .proxyB = .{ .points = &target, .count = 1, .radius = 0.0 },
        .transform = c.b3InvMulTransforms(transform, c.b3Transform_identity),
        .useRadii = true,
    };

    var cache = std.mem.zeroes(c.b3SimplexCache);
    const output = c.b3ShapeDistance(&input, &cache, null, 0);

    // Witness point comes back in frame A, lift it back to the query frame
    return c.b3TransformPoint(transform, output.pointA);
}

// https://en.wikipedia.org/wiki/Density_of_air
// https://www.engineeringtoolbox.com/wind-load-d_1775.html
// force = 0.5 * air_density * velocity^2 * area
// https://en.wikipedia.org/wiki/Lift_(force)
// B3_DEBUG_WIND is 0 in the C: its debug line drawing is not ported.
pub export fn b3Shape_ApplyWind(shapeId: c.b3ShapeId, wind: c.b3Vec3, drag: f32, lift: f32, maxSpeed: f32, wake: bool) void {
    const func = "b3Shape_ApplyWind";
    if (!checkInput(c.b3IsValidVec3(wind), "b3IsValidVec3( wind )", func)) return;
    if (!checkInput(c.b3IsValidFloat(drag), "b3IsValidFloat( drag )", func)) return;
    if (!checkInput(c.b3IsValidFloat(lift), "b3IsValidFloat( lift )", func)) return;
    if (!checkInput(c.b3IsValidFloat(maxSpeed), "b3IsValidFloat( maxSpeed )", func)) return;

    const world = getWorld(shapeId.world0) orelse return;

    rec(world, "ShapeApplyWind", .{ .shape = shapeId, .wind = wind, .drag = drag, .lift = lift, .maxSpeed = maxSpeed, .wake = wake });

    const shape = getShape(world, shapeId);

    const shapeType = shape.type;
    if (shapeType != c.b3_sphereShape and shapeType != c.b3_capsuleShape and shapeType != c.b3_hullShape) {
        return;
    }

    const body = array.get(&world.bodies, shape.bodyId);

    if (body.type != c.b3_dynamicBody) {
        return;
    }

    if (body.setIndex == c.b3_disabledSet) {
        return;
    }

    if (body.setIndex >= c.b3_firstSleepingSet and wake == false) {
        return;
    }

    if (body.setIndex != c.b3_awakeSet) {
        // Must wake for state to exist
        _ = c.b3WakeBodyWithLock(world, body);
    }

    base.assert(body.setIndex == c.b3_awakeSet);

    const sim: *c.b3BodySim = c.b3GetBodySim(world, body);
    const state: *c.b3BodyState = c.b3GetBodyState(world, body);
    // Only the rotation is used below, so the demoted world transform is exact
    const transform = c.b3ToRelativeTransform(sim.transform, c.b3Pos_zero);

    const lengthUnits = c.b3GetLengthUnitsPerMeter();
    const volumeUnits = lengthUnits * lengthUnits * lengthUnits;

    const airDensity = 1.2250 / (volumeUnits);

    var force: c.b3Vec3 = .{};
    var torque: c.b3Vec3 = .{};

    switch (shape.type) {
        c.b3_sphereShape => {
            const radius = shape.unnamed_0.sphere.radius;
            const centroid = shape.localCentroid;
            const lever = c.b3RotateVector(transform.q, c.b3Sub(centroid, sim.localCenter));
            const shapeVelocity = c.b3Add(state.linearVelocity, c.b3Cross(state.angularVelocity, lever));
            const relativeVelocity = c.b3MulSub(wind, drag, shapeVelocity);
            var speed: f32 = undefined;
            const direction = c.b3GetLengthAndNormalize(&speed, relativeVelocity);
            speed = c.b3MinFloat(speed, maxSpeed);
            const projectedArea = c.B3_PI * radius * radius;
            force = c.b3MulSV(0.5 * airDensity * projectedArea * speed * speed, direction);
            torque = c.b3Cross(lever, force);
        },

        c.b3_capsuleShape => {
            const centroid = shape.localCentroid;
            const lever = c.b3RotateVector(transform.q, c.b3Sub(centroid, sim.localCenter));
            const shapeVelocity = c.b3Add(state.linearVelocity, c.b3Cross(state.angularVelocity, lever));
            const relativeVelocity = c.b3MulSub(wind, drag, shapeVelocity);
            var speed: f32 = undefined;
            const direction = c.b3GetLengthAndNormalize(&speed, relativeVelocity);
            speed = c.b3MinFloat(speed, maxSpeed);

            var d = c.b3Sub(shape.unnamed_0.capsule.center2, shape.unnamed_0.capsule.center1);
            d = c.b3RotateVector(transform.q, d);

            const radius = shape.unnamed_0.capsule.radius;
            const projectedArea = c.B3_PI * radius * radius + 2.0 * radius * c.b3Length(c.b3Cross(d, direction));

            // Normal that opposes the wind
            const e = c.b3Normalize(d);
            const normal = c.b3Sub(c.b3MulSV(c.b3Dot(direction, e), e), direction);

            // portion of wind that is perpendicular to surface
            const liftDirection = c.b3Cross(c.b3Cross(normal, direction), direction);

            const forceMagnitude = 0.5 * airDensity * projectedArea * speed * speed;
            force = c.b3MulSV(forceMagnitude, c.b3MulAdd(direction, lift, liftDirection));

            const edgeLever = c.b3MulAdd(lever, radius, normal);
            torque = c.b3Cross(edgeLever, force);
        },

        c.b3_hullShape => {
            const hull = shape.unnamed_0.hull;
            const matrix = c.b3MakeMatrixFromQuat(transform.q);

            const faceCount = hull.*.faceCount;
            const points = c.b3GetHullPoints(hull);
            const faces = c.b3GetHullFaces(hull);
            const edges = c.b3GetHullEdges(hull);
            const planes = c.b3GetHullPlanes(hull);

            const linearVelocity = state.linearVelocity;
            const angularVelocity = state.angularVelocity;
            const localCenterOfMass = sim.localCenter;

            var i: c_int = 0;
            while (i < faceCount) : (i += 1) {
                // Half-edge indices stand in for the C's edge pointers.
                const edge1 = faces[@intCast(i)].edge;
                var edge2 = edges[edge1].next;
                var edge3 = edges[edge2].next;

                base.assert(edge1 != edge3);
                base.assert(edges[edge1].origin < hull.*.vertexCount);
                base.assert(edges[edge2].origin < hull.*.vertexCount);

                const localPoint1 = points[edges[edge1].origin];
                var localPoint2 = points[edges[edge2].origin];
                const v1 = c.b3MulMV(matrix, localPoint1);
                var v2 = c.b3MulMV(matrix, localPoint2);
                const normal = c.b3MulMV(matrix, planes[@intCast(i)].normal);

                while (true) {
                    base.assert(edges[edge3].origin < hull.*.vertexCount);
                    const localPoint3 = points[edges[edge3].origin];
                    const v3 = c.b3MulMV(matrix, localPoint3);

                    // Triangle center
                    const localCenter = c.b3MulSV(0.333333, c.b3Add(localPoint1, c.b3Add(localPoint2, localPoint3)));

                    // Lever arm from center of mass to triangle center in world space
                    const lever = c.b3MulMV(matrix, c.b3Sub(localCenter, localCenterOfMass));

                    // Velocity of the triangle center in world space
                    const centerVelocity = c.b3Add(linearVelocity, c.b3Cross(angularVelocity, lever));

                    const relativeVelocity = c.b3MulSub(wind, drag, centerVelocity);
                    var speed: f32 = undefined;
                    const direction = c.b3GetLengthAndNormalize(&speed, relativeVelocity);

                    // Check for back-side
                    if (c.b3Dot(normal, direction) < -std.math.floatEps(f32)) {
                        const projectedArea = -0.5 * c.b3Dot(c.b3Cross(c.b3Sub(v2, v1), c.b3Sub(v3, v1)), direction);
                        validate(projectedArea >= -std.math.floatEps(f32));

                        const liftDirection = c.b3Cross(c.b3Cross(normal, direction), direction);

                        speed = c.b3MinFloat(speed, maxSpeed);

                        const forceMagnitude = 0.5 * airDensity * projectedArea * speed * speed;
                        const deltaForce = c.b3MulSV(forceMagnitude, c.b3MulAdd(direction, lift, liftDirection));
                        const deltaTorque = c.b3Cross(lever, deltaForce);

                        force = c.b3Add(force, deltaForce);
                        torque = c.b3Add(torque, deltaTorque);
                    }

                    edge2 = edge3;
                    edge3 = edges[edge3].next;
                    v2 = v3;
                    localPoint2 = localPoint3;

                    if (edge1 == edge3) break;
                }
            }
        },

        else => {},
    }

    sim.force = c.b3Add(sim.force, force);
    sim.torque = c.b3Add(sim.torque, torque);
}

const MeshImpactContext = struct {
    toiInput: c.b3TOIInput = std.mem.zeroes(c.b3TOIInput),
    toiOutput: c.b3TOIOutput = std.mem.zeroes(c.b3TOIOutput),
    // Centroid of shape in body B local space
    localCentroidB: c.b3Vec3 = .{},
    // Centroid of shape at beginning and end of sweep in mesh local space. Used for early out.
    meshLocalCentroidB1: c.b3Vec3 = .{},
    meshLocalCentroidB2: c.b3Vec3 = .{},
    fallbackRadius: f32 = 0,
    isSensor: bool = false,
};

/// Implements b3MeshQueryFcn
fn meshTimeOfImpactFcn(a: c.b3Vec3, b: c.b3Vec3, p3: c.b3Vec3, triangleIndex: c_int, context: ?*anyopaque) callconv(.c) bool {
    _ = triangleIndex;

    const toiContext: *MeshImpactContext = @ptrCast(@alignCast(context));

    // Early out for parallel movement
    const c1 = toiContext.meshLocalCentroidB1;
    const c2 = toiContext.meshLocalCentroidB2;

    const n = c.b3Normalize(c.b3Cross(c.b3Sub(b, a), c.b3Sub(p3, a)));
    const offset1 = c.b3Dot(n, c.b3Sub(c1, a));
    const offset2 = c.b3Dot(n, c.b3Sub(c2, a));

    if (offset1 < 0.0) {
        // Started behind or finished in front
        return true;
    }

    if (toiContext.isSensor == false and offset1 - offset2 < toiContext.fallbackRadius and offset2 > toiContext.fallbackRadius) {
        // Finished in front
        return true;
    }

    const triangle = [3]c.b3Vec3{ a, b, p3 };
    toiContext.toiInput.proxyA.points = &triangle;
    toiContext.toiInput.proxyA.count = 3;

    var output = c.b3TimeOfImpact(&toiContext.toiInput);

    // It is possible for a hit at fraction == 0

    if (0.0 < output.fraction and output.fraction < toiContext.toiInput.maxFraction) {
        toiContext.toiOutput = output;
        toiContext.toiInput.maxFraction = output.fraction;
    } else if (0.0 == output.fraction) {
        // fallback to TOI of a small circle around the fast shape centroid
        var fallbackInput = toiContext.toiInput;
        fallbackInput.proxyB = .{ .points = &toiContext.localCentroidB, .count = 1, .radius = toiContext.fallbackRadius + linearSlop() };
        output = c.b3TimeOfImpact(&fallbackInput);

        if (0.0 < output.fraction and output.fraction < toiContext.toiInput.maxFraction) {
            toiContext.toiOutput = output;
            toiContext.toiInput.maxFraction = output.fraction;
            toiContext.toiOutput.usedFallback = true;
        }
    }

    // Continue the query
    return true;
}

const CompoundImpactContext = struct {
    toiInput: c.b3TOIInput = std.mem.zeroes(c.b3TOIInput),
    toiOutput: c.b3TOIOutput = std.mem.zeroes(c.b3TOIOutput),
    compoundTransform: c.b3Transform = std.mem.zeroes(c.b3Transform),

    // Bounds local to compound
    localSweepBoundsB: c.b3AABB = .{},

    // Centroid of shape in body B local space
    localCentroidB: c.b3Vec3 = .{},
    fallbackRadius: f32 = 0,
};

/// Implements b3CompoundQueryFcn
fn compoundTimeOfImpactFcn(compound: [*c]const c.b3CompoundData, childIndex: c_int, context: ?*anyopaque) callconv(.c) bool {
    const toiContext: *CompoundImpactContext = @ptrCast(@alignCast(context));

    const child = c.b3GetCompoundChild(compound, childIndex);

    var output = std.mem.zeroes(c.b3TOIOutput);
    toiContext.toiInput.sweepA = c.b3MakeCompoundChildSweep(toiContext.compoundTransform, child.transform);

    switch (child.type) {
        c.b3_capsuleShape => {
            toiContext.toiInput.proxyA.points = &child.unnamed_0.capsule.center1;
            toiContext.toiInput.proxyA.count = 2;
            toiContext.toiInput.proxyA.radius = child.unnamed_0.capsule.radius;
            output = c.b3TimeOfImpact(&toiContext.toiInput);
        },

        c.b3_hullShape => {
            toiContext.toiInput.proxyA.points = c.b3GetHullPoints(child.unnamed_0.hull);
            toiContext.toiInput.proxyA.count = child.unnamed_0.hull.*.vertexCount;
            toiContext.toiInput.proxyA.radius = 0.0;
            output = c.b3TimeOfImpact(&toiContext.toiInput);
        },

        c.b3_meshShape => {
            var meshContext: MeshImpactContext = .{};
            meshContext.toiInput = toiContext.toiInput;
            meshContext.isSensor = false;
            meshContext.localCentroidB = toiContext.localCentroidB;
            meshContext.fallbackRadius = toiContext.fallbackRadius;

            const meshWorldTransform = c.b3MulTransforms(toiContext.compoundTransform, child.transform);

            const sweepB = &toiContext.toiInput.sweepB;
            const xfB1: c.b3Transform = .{
                .p = c.b3Sub(sweepB.c1, c.b3RotateVector(sweepB.q1, sweepB.localCenter)),
                .q = sweepB.q1,
            };

            const xfB2: c.b3Transform = .{
                .p = c.b3Sub(sweepB.c2, c.b3RotateVector(sweepB.q2, sweepB.localCenter)),
                .q = sweepB.q2,
            };

            meshContext.meshLocalCentroidB1 =
                c.b3InvTransformPoint(meshWorldTransform, c.b3TransformPoint(xfB1, meshContext.localCentroidB));
            meshContext.meshLocalCentroidB2 =
                c.b3InvTransformPoint(meshWorldTransform, c.b3TransformPoint(xfB2, meshContext.localCentroidB));

            // Bounds local to mesh
            const localBounds = c.b3AABB_Transform(c.b3InvertTransform(child.transform), toiContext.localSweepBoundsB);

            c.b3QueryMesh(&child.unnamed_0.mesh, localBounds, &meshTimeOfImpactFcn, &meshContext);

            output = meshContext.toiOutput;
        },

        c.b3_sphereShape => {
            toiContext.toiInput.proxyA.points = &child.unnamed_0.sphere.center;
            toiContext.toiInput.proxyA.count = 1;
            toiContext.toiInput.proxyA.radius = child.unnamed_0.sphere.radius;
            output = c.b3TimeOfImpact(&toiContext.toiInput);
        },

        else => base.assert(false),
    }

    if (0.0 < output.fraction and output.fraction < toiContext.toiInput.maxFraction) {
        toiContext.toiOutput = output;
        toiContext.toiInput.maxFraction = output.fraction;
    }

    // Clear this to be safe
    toiContext.toiInput.proxyA = std.mem.zeroes(c.b3ShapeProxy);

    // Continue the query
    return true;
}

pub export fn b3ShapeTimeOfImpact(shapeA: *c.b3Shape, shapeB: *c.b3Shape, sweepA: *c.b3Sweep, sweepB: *c.b3Sweep, maxFraction: f32) c.b3TOIOutput {
    const isSensor = shapeA.sensorIndex != c.B3_NULL_INDEX;

    const typeA = shapeA.type;
    if (typeA == c.b3_compoundShape) {
        // todo implement b3CompoundTimeOfImpact
        var context: CompoundImpactContext = .{};
        context.toiInput.proxyB = b3MakeShapeProxy(shapeB);
        context.toiInput.sweepB = sweepB.*;
        context.toiInput.maxFraction = maxFraction;

        context.compoundTransform = .{
            .p = sweepA.c1,
            .q = sweepA.q1,
        };

        const localCentroidB = b3GetShapeCentroid(shapeB);
        context.localCentroidB = localCentroidB;

        const minExtent = b3ComputeShapeMinExtent(shapeB, context.localCentroidB);
        context.fallbackRadius = c.b3MaxFloat(0.75 * minExtent, speculativeDistance());

        // Swept bounds of shapeB
        const bounds = b3ComputeSweptShapeAABB(shapeB, sweepB, maxFraction);

        // Bounds local to mesh
        const localBounds = c.b3AABB_Transform(c.b3InvertTransform(context.compoundTransform), bounds);
        context.localSweepBoundsB = localBounds;

        c.b3QueryCompound(shapeA.unnamed_0.compound, localBounds, &compoundTimeOfImpactFcn, &context);

        return context.toiOutput;
    }

    if (typeA == c.b3_heightShape or typeA == c.b3_meshShape) {
        // todo implement b3MeshTimeOfImpact and b3HeightFieldTimeOfImpact
        // Note: assuming mesh is static

        var context: MeshImpactContext = .{};
        context.toiInput.sweepA = sweepA.*;
        context.toiInput.proxyA.count = 3;
        context.toiInput.proxyB = b3MakeShapeProxy(shapeB);
        context.toiInput.sweepB = sweepB.*;
        context.toiInput.maxFraction = maxFraction;
        context.isSensor = isSensor;

        const localCentroidB = b3GetShapeCentroid(shapeB);
        context.localCentroidB = localCentroidB;

        // Assume mesh is static
        const xfA: c.b3Transform = .{
            .p = c.b3Sub(sweepA.c1, c.b3RotateVector(sweepA.q1, sweepA.localCenter)),
            .q = sweepA.q1,
        };

        const xfB1: c.b3Transform = .{
            .p = c.b3Sub(sweepB.c1, c.b3RotateVector(sweepB.q1, sweepB.localCenter)),
            .q = sweepB.q1,
        };

        const xfB2: c.b3Transform = .{
            .p = c.b3Sub(sweepB.c2, c.b3RotateVector(sweepB.q2, sweepB.localCenter)),
            .q = sweepB.q2,
        };

        context.meshLocalCentroidB1 = c.b3InvTransformPoint(xfA, c.b3TransformPoint(xfB1, localCentroidB));
        context.meshLocalCentroidB2 = c.b3InvTransformPoint(xfA, c.b3TransformPoint(xfB2, localCentroidB));

        const minExtent = b3ComputeShapeMinExtent(shapeB, context.localCentroidB);
        context.fallbackRadius = c.b3MaxFloat(0.5 * minExtent, linearSlop());

        // Swept bounds of shapeB
        // todo pass in xfA to get local bounds directly
        const bounds = b3ComputeSweptShapeAABB(shapeB, sweepB, maxFraction);

        // Bounds local to mesh
        const localBounds = c.b3AABB_Transform(c.b3InvertTransform(xfA), bounds);

        if (typeA == c.b3_meshShape) {
            c.b3QueryMesh(&shapeA.unnamed_0.mesh, localBounds, &meshTimeOfImpactFcn, &context);
        } else if (typeA == c.b3_heightShape) {
            c.b3QueryHeightField(shapeA.unnamed_0.heightField, localBounds, &meshTimeOfImpactFcn, &context);
        }

        return context.toiOutput;
    }

    base.assert(shapeB.type != c.b3_compoundShape and shapeB.type != c.b3_meshShape and shapeB.type != c.b3_heightShape);

    const input: c.b3TOIInput = .{
        .proxyA = b3MakeShapeProxy(shapeA),
        .proxyB = b3MakeShapeProxy(shapeB),
        .sweepA = sweepA.*,
        .sweepB = sweepB.*,
        .maxFraction = maxFraction,
    };

    // The C's disabled (#if 0) convex fallback is not ported.
    return c.b3TimeOfImpact(&input);
}

/// Resolve the user material id for a hit point on the given shape. Mesh/heightfield shapes
/// use the manifold-point triangleIndex to pick a per-triangle material. Compound shapes use
/// the contact's childIndex to find the participating child, then for a mesh child apply the
/// child's materialIndices indirection on top of the per-triangle index. Convex shapes fall
/// back to materials[0]. childIndex is unused for non-compound shapes.
pub export fn b3GetShapeUserMaterialId(shape: *const c.b3Shape, childIndex: c_int, triangleIndex: c_int) u64 {
    if (shape.materialCount == 0) {
        return 0;
    }

    var materialIndex: c_int = 0;
    if (shape.type == c.b3_meshShape) {
        const indices = c.b3GetMeshMaterialIndices(shape.unnamed_0.mesh.data);
        if (indices != null) {
            materialIndex = indices[@intCast(triangleIndex)];
        }
    } else if (shape.type == c.b3_heightShape) {
        materialIndex = c.b3GetHeightFieldMaterial(shape.unnamed_0.heightField, triangleIndex);
    } else if (shape.type == c.b3_compoundShape) {
        const child = c.b3GetCompoundChild(shape.unnamed_0.compound, childIndex);
        if (child.type == c.b3_meshShape) {
            const indices = c.b3GetMeshMaterialIndices(child.unnamed_0.mesh.data);
            const meshMaterialIndex: c_int = if (indices != null) indices[@intCast(triangleIndex)] else 0;
            base.assert(0 <= meshMaterialIndex and meshMaterialIndex < child.materialCount);
            materialIndex = child.materialIndices[@intCast(meshMaterialIndex)];
        } else {
            materialIndex = child.materialIndices[0];
        }
    }

    materialIndex = c.b3ClampInt(materialIndex, 0, shape.materialCount - 1);
    return shapeMaterials(shape)[@intCast(materialIndex)].userMaterialId;
}

// ── Coupling API ─────────────────────────────────────────────────────────────

pub export fn b3Shape_GetGeometries(shapeIds: [*c]const c.b3ShapeId, count: c_int, geometries: [*c]c.b3ShapeGeometry) c_int {
    base.assert(shapeIds != null and geometries != null);
    var i: c_int = 0;
    while (i < count) : (i += 1) {
        const g: *c.b3ShapeGeometry = geometries + @as(usize, @intCast(i));
        g.* = std.mem.zeroes(c.b3ShapeGeometry);
        g.bodyId = c.b3_nullBodyId;

        const shapeId = shapeIds[@intCast(i)];
        if (c.b3Shape_IsValid(shapeId) == false) {
            continue;
        }

        g.type = b3Shape_GetType(shapeId);
        g.bodyId = b3Shape_GetBody(shapeId);
        if (g.type == c.b3_sphereShape) {
            g.sphere = b3Shape_GetSphere(shapeId);
        } else if (g.type == c.b3_capsuleShape) {
            g.capsule = b3Shape_GetCapsule(shapeId);
        }
        g.aabb = b3Shape_GetAABB(shapeId);
        g.friction = b3Shape_GetFriction(shapeId);
        g.restitution = b3Shape_GetRestitution(shapeId);
        g.isSensor = b3Shape_IsSensor(shapeId);
        g.isValid = true;
    }
    return count;
}

fn closestPointToSphereWorld(center: c.b3Vec3, radius: f32, p: c.b3Vec3) c.b3ClosestPoint {
    var r = std.mem.zeroes(c.b3ClosestPoint);
    const d = c.b3Sub(p, center);
    const len = c.b3Length(d);
    const n = if (len > 1.0e-6) c.b3MulSV(1.0 / len, d) else c.b3Vec3{ .x = 0.0, .y = 0.0, .z = 1.0 };
    r.normal = n;
    r.distance = len - radius;
    r.point = c.b3MulAdd(center, radius, n);
    r.isValid = true;
    return r;
}

pub export fn b3Shape_GetClosestPoints(shapeIds: [*c]const c.b3ShapeId, points: [*c]const c.b3Pos, count: c_int, results: [*c]c.b3ClosestPoint) void {
    base.assert(shapeIds != null and points != null and results != null);
    var i: c_int = 0;
    while (i < count) : (i += 1) {
        const r: *c.b3ClosestPoint = results + @as(usize, @intCast(i));
        r.* = std.mem.zeroes(c.b3ClosestPoint);

        const shapeId = shapeIds[@intCast(i)];
        if (c.b3Shape_IsValid(shapeId) == false) {
            continue;
        }

        const world: *c.b3World = c.b3GetWorld(shapeId.world0);
        const shape = getShape(world, shapeId);
        const body = array.get(&world.bodies, shape.bodyId);

        // Same float carve-out as b3Shape_GetClosestPoint: the query runs relative to the origin.
        const xf = c.b3ToRelativeTransform(c.b3GetBodyTransformQuick(world, body), c.b3Pos_zero);
        const point = points[@intCast(i)];
        const p: c.b3Vec3 = .{ .x = point.x, .y = point.y, .z = point.z };

        switch (shape.type) {
            c.b3_sphereShape => {
                const center = c.b3TransformPoint(xf, shape.unnamed_0.sphere.center);
                r.* = closestPointToSphereWorld(center, shape.unnamed_0.sphere.radius, p);
            },

            c.b3_capsuleShape => {
                const c1 = c.b3TransformPoint(xf, shape.unnamed_0.capsule.center1);
                const c2 = c.b3TransformPoint(xf, shape.unnamed_0.capsule.center2);
                const e = c.b3Sub(c2, c1);
                const ee = c.b3Dot(e, e);
                const t = if (ee > 0.0) c.b3ClampFloat(c.b3Dot(c.b3Sub(p, c1), e) / ee, 0.0, 1.0) else 0.0;
                const q = c.b3MulAdd(c1, t, e);
                r.* = closestPointToSphereWorld(q, shape.unnamed_0.capsule.radius, p);
            },

            c.b3_hullShape => {
                const hull = shape.unnamed_0.hull;
                const planes = c.b3GetHullPlanes(hull);
                const planeCount = hull.*.faceCount;
                const pl = c.b3InvTransformPoint(xf, p);

                var maxSep: f32 = -std.math.floatMax(f32);
                var maxIndex: c_int = 0;
                var k: c_int = 0;
                while (k < planeCount) : (k += 1) {
                    const s = c.b3PlaneSeparation(planes[@intCast(k)], pl);
                    if (s > maxSep) {
                        maxSep = s;
                        maxIndex = k;
                    }
                }

                if (maxSep <= 0.0) {
                    // inside: the least-penetrated face is the nearest surface
                    const nl = planes[@intCast(maxIndex)].normal;
                    const ql = c.b3MulAdd(pl, -maxSep, nl);
                    r.point = c.b3TransformPoint(xf, ql);
                    r.normal = c.b3RotateVector(xf.q, nl);
                    r.distance = maxSep;
                } else {
                    // outside: GJK witness from the existing query, normal from the offset
                    const witness = b3Shape_GetClosestPoint(shapeId, p);
                    const d = c.b3Sub(p, witness);
                    const len = c.b3Length(d);
                    r.point = witness;
                    r.distance = len;
                    r.normal = if (len > 1.0e-6) c.b3MulSV(1.0 / len, d) else c.b3RotateVector(xf.q, planes[@intCast(maxIndex)].normal);
                }
                r.isValid = true;
            },

            // mesh, height field, compound: no point distance query in Box3D
            else => {},
        }
    }
}
