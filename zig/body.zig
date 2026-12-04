//! Port of src/body.c.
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

/// b3GetUnlockedWorld as an optional: NULL when the world is locked or invalid.
fn unlockedWorld(index: u16) ?*c.b3World {
    return c.b3GetUnlockedWorld(index);
}

/// B3_HUGE: c.B3_HUGE calls b3GetLengthUnitsPerMeter at comptime.
fn huge() f32 {
    return 1.0e5 * c.b3GetLengthUnitsPerMeter();
}

/// B3_SPECULATIVE_DISTANCE (4 * B3_LINEAR_SLOP), same reason as huge().
fn speculativeDistance() f32 {
    return 4.0 * (0.005 * c.b3GetLengthUnitsPerMeter());
}

/// `cond ? flag : 0` on a uint32_t flags word.
fn flagIf(cond: bool, flag: c_int) u32 {
    return if (cond) @intCast(flag) else 0;
}

fn bits(flag: c_int) u32 {
    return @intCast(flag);
}

/// shape.h b3GetShapeMaterials (translate-c drops the C's const cast).
fn shapeMaterials(shape: *const c.b3Shape) [*]const c.b3SurfaceMaterial {
    return if (shape.materials != null) shape.materials else @ptrCast(&shape.material);
}

/// Get a validated body from a world using an id.
pub export fn b3GetBodyFullId(world: *c.b3World, bodyId: c.b3BodyId) *c.b3Body {
    base.assert(c.b3Body_IsValid(bodyId));

    // id index starts at one so that zero can represent null
    return array.get(&world.bodies, bodyId.index1 - 1);
}

pub export fn b3GetBodyTransformQuick(world: *c.b3World, body: *c.b3Body) c.b3WorldTransform {
    const set = c.b3GetSolverSet(world, body.setIndex);
    const bodySim = array.get(&set.*.bodySims, body.localIndex);
    return bodySim.transform;
}

pub export fn b3GetBodyTransform(world: *c.b3World, bodyId: c_int) c.b3WorldTransform {
    const body = array.get(&world.bodies, bodyId);
    return b3GetBodyTransformQuick(world, body);
}

/// Create a b3BodyId from a raw id.
pub export fn b3MakeBodyId(world: *c.b3World, bodyId: c_int) c.b3BodyId {
    const body = array.get(&world.bodies, bodyId);
    return .{ .index1 = bodyId + 1, .world0 = world.worldId, .generation = body.generation };
}

pub export fn b3GetBodySim(world: *c.b3World, body: *c.b3Body) *c.b3BodySim {
    const set = c.b3GetSolverSet(world, body.setIndex);
    return array.get(&set.*.bodySims, body.localIndex);
}

pub export fn b3GetBodyState(world: *c.b3World, body: *c.b3Body) ?*c.b3BodyState {
    if (body.setIndex == c.b3_awakeSet) {
        const set = c.b3GetSolverSet(world, c.b3_awakeSet);
        return array.get(&set.*.bodyStates, body.localIndex);
    }

    return null;
}

pub export fn b3RefreshBodyContactIndices(world: *c.b3World, body: *c.b3Body) void {
    const encodedBodySimIndex = c.b3EncodeBodySimIndex(body);

    var contactKey = body.headContactKey;
    while (contactKey != c.B3_NULL_INDEX) {
        const edgeIndex = contactKey & 1;
        const contactId = contactKey >> 1;

        const contact = array.get(&world.contacts, contactId);
        contactKey = contact.edges[@intCast(edgeIndex)].nextKey;

        if (edgeIndex == 0) {
            contact.encodedBodySimA = encodedBodySimIndex;
        } else {
            contact.encodedBodySimB = encodedBodySimIndex;
        }
    }
}

pub export fn b3SyncBodyFlags(world: *c.b3World, body: *c.b3Body) void {
    const bodySim = b3GetBodySim(world, body);

    // Preserve the sim only flags: fast for contact recycling, time of impact for debug draw.
    bodySim.flags = (bodySim.flags & bits(c.b3_isFast | c.b3_hadTimeOfImpact)) | (body.flags & ~bits(c.b3_bodyTransientFlags));

    if (b3GetBodyState(world, body)) |bodyState| {
        bodyState.flags = body.flags & ~bits(c.b3_bodyTransientFlags);
    }
}

fn createIslandForBody(world: *c.b3World, setIndex: c_int, body: *c.b3Body) void {
    base.assert(body.islandId == c.B3_NULL_INDEX);
    base.assert(setIndex != c.b3_disabledSet);

    const island: *c.b3Island = c.b3CreateIsland(world, setIndex);
    array.push(&island.bodies, body.id);
    body.islandId = island.islandId;
    body.islandIndex = 0;

    c.b3ValidateIsland(world, island.islandId);
}

fn removeBodyFromIsland(world: *c.b3World, body: *c.b3Body) void {
    if (body.islandId == c.B3_NULL_INDEX) {
        base.assert(body.islandIndex == c.B3_NULL_INDEX);
        return;
    }

    const islandId = body.islandId;
    const island = array.get(&world.islands, islandId);
    {
        const localIndex = body.islandIndex;
        const movedBodyId = island.bodies.data[@intCast(island.bodies.count - 1)];
        island.bodies.data[@intCast(localIndex)] = movedBodyId;
        validate(world.bodies.data[@intCast(movedBodyId)].islandIndex == island.bodies.count - 1);
        world.bodies.data[@intCast(movedBodyId)].islandIndex = localIndex;
        island.bodies.count -= 1;
    }

    if (island.bodies.count == 0) {
        // Destroy empty island
        base.assert(island.contacts.count == 0);
        base.assert(island.joints.count == 0);

        // Free the island
        c.b3DestroyIsland(world, island.islandId);
    } else {
        c.b3ValidateIsland(world, islandId);
    }

    body.islandId = c.B3_NULL_INDEX;
    body.islandIndex = c.B3_NULL_INDEX;
}

fn destroyBodyContacts(world: *c.b3World, body: *c.b3Body, wakeBodies: bool) void {
    // Destroy the attached contacts
    var edgeKey = body.headContactKey;
    while (edgeKey != c.B3_NULL_INDEX) {
        const contactId = edgeKey >> 1;
        const edgeIndex = edgeKey & 1;

        const contact = array.get(&world.contacts, contactId);
        edgeKey = contact.edges[@intCast(edgeIndex)].nextKey;
        c.b3DestroyContact(world, contact, wakeBodies);
    }

    c.b3ValidateSolverSets(world);
}

pub export fn b3CreateBody(worldId: c.b3WorldId, def: *const c.b3BodyDef) c.b3BodyId {
    const func = "b3CreateBody";
    base.assert(def.internalValue == c.B3_SECRET_COOKIE);
    if (!checkInput(c.b3IsValidPosition(def.position), "b3IsValidPosition( def->position )", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidQuat(def.rotation), "b3IsValidQuat( def->rotation )", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidVec3(def.linearVelocity), "b3IsValidVec3( def->linearVelocity )", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidVec3(def.angularVelocity), "b3IsValidVec3( def->angularVelocity )", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidFloat(def.linearDamping) and def.linearDamping >= 0.0, "b3IsValidFloat( def->linearDamping ) && def->linearDamping >= 0.0f", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidFloat(def.angularDamping) and def.angularDamping >= 0.0, "b3IsValidFloat( def->angularDamping ) && def->angularDamping >= 0.0f", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidFloat(def.sleepThreshold) and def.sleepThreshold >= 0.0, "b3IsValidFloat( def->sleepThreshold ) && def->sleepThreshold >= 0.0f", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidFloat(def.safetyFactor) and def.safetyFactor >= 0.0, "b3IsValidFloat( def->safetyFactor ) && def->safetyFactor >= 0.0f", func)) return c.b3_nullBodyId;
    if (!checkInput(c.b3IsValidFloat(def.gravityScale), "b3IsValidFloat( def->gravityScale )", func)) return c.b3_nullBodyId;

    const world: *c.b3World = c.b3GetUnlockedWorldFromId(worldId) orelse return c.b3_nullBodyId;

    world.locked = true;

    const isAwake = (def.isAwake or def.enableSleep == false) and def.isEnabled;

    // determine the solver set
    var setId: c_int = undefined;
    if (def.isEnabled == false) {
        // any body type can be disabled
        setId = c.b3_disabledSet;
    } else if (def.type == c.b3_staticBody) {
        setId = c.b3_staticSet;
    } else if (isAwake == true) {
        setId = c.b3_awakeSet;
    } else {
        // new set for a sleeping body in its own island
        setId = c.b3AllocId(&world.solverSetIdPool);
        if (setId == c.b3GetSolverSetCount(world)) {
            // Create a zero initialized solver set. All sub-arrays are also zero initialized.
            array.push(&world.sleepingSets, std.mem.zeroes(c.b3SolverSet));
        } else {
            base.assert(c.b3GetSolverSet(world, setId).*.setIndex == c.B3_NULL_INDEX);
        }

        c.b3GetSolverSet(world, setId).*.setIndex = setId;
    }

    base.assert(0 <= setId and setId < c.b3GetSolverSetCount(world));

    const bodyId = c.b3AllocId(&world.bodyIdPool);

    const set: *c.b3SolverSet = c.b3GetSolverSet(world, setId);
    const bodySim = array.emplace(&set.bodySims);
    @memset(std.mem.asBytes(bodySim), 0);
    bodySim.transform.p = def.position;
    bodySim.transform.q = def.rotation;
    bodySim.center = def.position;
    bodySim.rotation0 = bodySim.transform.q;
    bodySim.center0 = bodySim.center;
    bodySim.localCenter = c.b3Vec3_zero;
    bodySim.force = c.b3Vec3_zero;
    bodySim.torque = c.b3Vec3_zero;
    bodySim.invMass = 0.0;
    bodySim.inertia = c.b3Mat3_zero;
    bodySim.invInertiaLocal = c.b3Mat3_zero;
    bodySim.minExtent = huge();
    bodySim.maxExtent = c.b3Vec3_zero;
    bodySim.linearDamping = def.linearDamping;
    bodySim.angularDamping = def.angularDamping;
    bodySim.gravityScale = def.gravityScale;
    bodySim.bodyId = bodyId;
    bodySim.flags = flagIf(def.fixedRotation, c.b3_fixedRotation);
    bodySim.flags |= flagIf(def.isBullet, c.b3_isBullet);
    bodySim.flags |= flagIf(def.allowFastRotation, c.b3_allowFastRotation);
    bodySim.flags |= flagIf(def.type == c.b3_dynamicBody, c.b3_dynamicFlag);
    bodySim.flags |= flagIf(def.enableSleep, c.b3_enableSleep);
    bodySim.flags |= flagIf(def.enableContactRecycling, c.b3_enableContactRecycling);

    if (setId == c.b3_awakeSet) {
        const bodyState = array.emplace(&set.bodyStates);

        @memset(std.mem.asBytes(bodyState), 0);
        bodyState.linearVelocity = def.linearVelocity;
        bodyState.angularVelocity = if (def.fixedRotation) c.b3Vec3_zero else def.angularVelocity;
        bodyState.deltaRotation = c.b3Quat_identity;
        bodyState.flags = bodySim.flags;
    }

    if (bodyId == world.bodies.count) {
        array.push(&world.bodies, std.mem.zeroes(c.b3Body));
    } else {
        base.assert(world.bodies.data[@intCast(bodyId)].id == c.B3_NULL_INDEX);
    }

    const body = array.get(&world.bodies, bodyId);
    body.userData = def.userData;
    body.setIndex = setId;
    body.localIndex = set.bodySims.count - 1;
    body.generation +%= 1;
    body.headShapeId = c.B3_NULL_INDEX;
    body.shapeCount = 0;
    body.headChainId = c.B3_NULL_INDEX;
    body.headContactKey = c.B3_NULL_INDEX;
    body.contactCount = 0;
    body.headJointKey = c.B3_NULL_INDEX;
    body.jointCount = 0;
    body.islandId = c.B3_NULL_INDEX;
    body.islandIndex = c.B3_NULL_INDEX;
    body.bodyMoveIndex = c.B3_NULL_INDEX;
    body.id = bodyId;
    body.sleepThreshold = def.sleepThreshold;
    body.sleepTime = 0.0;
    body.sleepVelocity = 0.0;
    body.safetyFactor = def.safetyFactor;
    body.mass = 0.0;
    body.nameId = c.b3AddName(&world.names, def.name);
    body.type = def.type;
    body.flags = bodySim.flags;

    // dynamic and kinematic bodies that are enabled need a island
    if (setId >= c.b3_awakeSet) {
        createIslandForBody(world, setId, body);
    }

    c.b3ValidateSolverSets(world);

    const id: c.b3BodyId = .{ .index1 = bodyId + 1, .world0 = world.worldId, .generation = body.generation };

    world.locked = false;

    // B3_REC_CREATE
    if (world.recording != null) {
        const recCreateArgs: c.b3RecArgs_CreateBody = .{ .world = worldId, .def = def.* };
        c.b3RecWriteRet_CreateBody(world.recording, &recCreateArgs, id);
    }

    return id;
}

pub export fn b3IsBodyAwake(world: *c.b3World, body: *c.b3Body) bool {
    _ = world;
    return body.setIndex == c.b3_awakeSet;
}

pub export fn b3WakeBody(world: *c.b3World, body: *c.b3Body) bool {
    if (body.setIndex >= c.b3_firstSleepingSet) {
        c.b3WakeSolverSet(world, body.setIndex);
        c.b3ValidateSolverSets(world);
        return true;
    }

    return false;
}

pub export fn b3WakeBodyWithLock(world: *c.b3World, body: *c.b3Body) bool {
    base.assert(world.locked == false);
    world.locked = true;
    const woke = b3WakeBody(world, body);
    world.locked = false;
    return woke;
}

pub export fn b3DestroyBody(bodyId: c.b3BodyId) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "DestroyBody", .{ .body = bodyId });

    world.locked = true;

    const body = b3GetBodyFullId(world, bodyId);

    // Wake bodies attached to this body, even if this body is static.
    const wakeBodies = true;

    // Destroy the attached joints
    var edgeKey = body.headJointKey;
    while (edgeKey != c.B3_NULL_INDEX) {
        const jointId = edgeKey >> 1;
        const edgeIndex = edgeKey & 1;

        const joint = array.get(&world.joints, jointId);
        edgeKey = joint.edges[@intCast(edgeIndex)].nextKey;

        // Careful because this modifies the list being traversed
        c.b3DestroyJointInternal(world, joint, wakeBodies);
    }

    // Destroy all contacts attached to this body.
    destroyBodyContacts(world, body, wakeBodies);

    // Destroy the attached shapes and their broad-phase proxies.
    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);

        if (shape.type == c.b3_compoundShape) {
            base.assert(world.compoundShapeCount > 0);
            world.compoundShapeCount -= 1;
        }

        if (shape.sensorIndex != c.B3_NULL_INDEX) {
            c.b3DestroySensor(world, shape);
        }

        c.b3DestroyShapeProxy(shape, &world.broadPhase);

        c.b3DestroyShapeAllocations(world, shape);

        // Return shape to free list.
        c.b3FreeId(&world.shapeIdPool, shapeId);
        shape.id = c.B3_NULL_INDEX;

        shapeId = shape.nextShapeId;
    }

    removeBodyFromIsland(world, body);

    // Remove body sim from solver set that owns it
    const set: *c.b3SolverSet = c.b3GetSolverSet(world, body.setIndex);
    const movedIndex = array.removeSwap(&set.bodySims, body.localIndex);
    if (movedIndex != c.B3_NULL_INDEX) {
        // Fix moved body index
        const movedSim = array.get(&set.bodySims, body.localIndex);
        const movedId = movedSim.bodyId;
        const movedBody = array.get(&world.bodies, movedId);
        base.assert(movedBody.localIndex == movedIndex);
        movedBody.localIndex = body.localIndex;
        b3RefreshBodyContactIndices(world, movedBody);
    }

    // Remove body state from awake set
    if (body.setIndex == c.b3_awakeSet) {
        const result = array.removeSwap(&set.bodyStates, body.localIndex);
        _ = &result;
        base.assert(result == movedIndex);
    } else if (set.setIndex >= c.b3_firstSleepingSet and set.bodySims.count == 0) {
        // Remove solver set if it's now an orphan.
        c.b3DestroySolverSet(world, set.setIndex);
    }

    // Free body and id (preserve body revision)
    c.b3FreeId(&world.bodyIdPool, body.id);

    body.setIndex = c.B3_NULL_INDEX;
    body.localIndex = c.B3_NULL_INDEX;
    body.id = c.B3_NULL_INDEX;

    c.b3ValidateSolverSets(world);

    world.locked = false;
}

pub export fn b3Body_GetContactCapacity(bodyId: c.b3BodyId) c_int {
    const world = unlockedWorld(bodyId.world0) orelse return 0;

    const body = b3GetBodyFullId(world, bodyId);

    // Conservative and fast
    return body.contactCount;
}

pub export fn b3Body_GetContactData(bodyId: c.b3BodyId, contactData: [*c]c.b3ContactData, capacity: c_int) c_int {
    const world = unlockedWorld(bodyId.world0) orelse return 0;

    const body = b3GetBodyFullId(world, bodyId);

    var contactKey = body.headContactKey;
    var index: c_int = 0;
    while (contactKey != c.B3_NULL_INDEX and index < capacity) {
        const contactId = contactKey >> 1;
        const edgeIndex = contactKey & 1;

        const contact = array.get(&world.contacts, contactId);

        // Is contact touching?
        if ((contact.flags & bits(c.b3_contactTouchingFlag)) != 0) {
            const shapeA = array.get(&world.shapes, contact.shapeIdA);
            const shapeB = array.get(&world.shapes, contact.shapeIdB);

            const data = &contactData[@intCast(index)];
            data.contactId = .{ .index1 = contact.contactId + 1, .world0 = bodyId.world0, .padding = 0, .generation = contact.generation };
            data.shapeIdA = .{ .index1 = shapeA.id + 1, .world0 = bodyId.world0, .generation = shapeA.generation };
            data.shapeIdB = .{ .index1 = shapeB.id + 1, .world0 = bodyId.world0, .generation = shapeB.generation };
            data.manifolds = contact.manifolds;
            data.manifoldCount = contact.manifoldCount;
            index += 1;
        }

        contactKey = contact.edges[@intCast(edgeIndex)].nextKey;
    }

    base.assert(index <= capacity);

    return index;
}

pub export fn b3Body_ComputeAABB(bodyId: c.b3BodyId) c.b3AABB {
    const world = unlockedWorld(bodyId.world0) orelse return std.mem.zeroes(c.b3AABB);

    const body = b3GetBodyFullId(world, bodyId);
    if (body.headShapeId == c.B3_NULL_INDEX) {
        const transform = b3GetBodyTransform(world, body.id);
        const p = c.b3ToVec3(transform.p);
        return .{ .lowerBound = p, .upperBound = p };
    }

    var shape = array.get(&world.shapes, body.headShapeId);
    var aabb = shape.aabb;
    while (shape.nextShapeId != c.B3_NULL_INDEX) {
        shape = array.get(&world.shapes, shape.nextShapeId);
        aabb = c.b3AABB_Union(aabb, shape.aabb);
    }

    return aabb;
}

pub export fn b3Body_GetClosestPoint(bodyId: c.b3BodyId, result: *c.b3Vec3, target: c.b3Vec3) f32 {
    const world = unlockedWorld(bodyId.world0) orelse {
        result.* = std.mem.zeroes(c.b3Vec3);
        return 0.0;
    };

    const body = b3GetBodyFullId(world, bodyId);
    const worldTransform = b3GetBodyTransform(world, body.id);
    const transform = c.b3ToRelativeTransform(worldTransform, c.b3Pos_zero);

    var closestDistance: f32 = std.math.floatMax(f32);
    var closestPoint = transform.p;

    var input = std.mem.zeroes(c.b3DistanceInput);
    input.proxyA = .{ .points = &target, .count = 1, .radius = 0.0 };

    // Target rides in frame A at the origin, so the relative pose of the shape in A is the body transform
    input.transform = transform;
    input.useRadii = false;

    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;

        if (!isConvexMoverTarget(shape.type)) {
            continue;
        }

        input.proxyB = c.b3MakeShapeProxy(shape);

        var cache = std.mem.zeroes(c.b3SimplexCache);
        const output = c.b3ShapeDistance(&input, &cache, null, 0);
        if (output.distance < closestDistance) {
            closestDistance = output.distance;
            closestPoint = output.pointB;
        }
    }

    result.* = closestPoint;
    return closestDistance;
}

/// `type != b3_sphereShape && type != b3_capsuleShape && type != b3_hullShape`, negated.
fn isConvexMoverTarget(shapeType: c.b3ShapeType) bool {
    return !(shapeType != c.b3_sphereShape and shapeType != c.b3_capsuleShape and shapeType != c.b3_hullShape);
}

/// Shared tail of the ray and shape casts: the hit as a b3BodyCastResult.
fn castResult(world0: u16, shape: *c.b3Shape, origin: c.b3Pos, shapeOutput: c.b3CastOutput) c.b3BodyCastResult {
    // Careful with id, shapeId is the next shape.
    const id: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = world0, .generation = shape.generation };

    const materialIndex = c.b3ClampInt(shapeOutput.materialIndex, 0, shape.materialCount - 1);
    const userMaterialId = shapeMaterials(shape)[@intCast(materialIndex)].userMaterialId;

    return .{
        .shapeId = id,
        .point = c.b3OffsetPos(origin, shapeOutput.point),
        .normal = shapeOutput.normal,
        .fraction = shapeOutput.fraction,
        .triangleIndex = shapeOutput.triangleIndex,
        .userMaterialId = userMaterialId,
        .iterations = shapeOutput.iterations,
        .hit = true,
    };
}

pub export fn b3Body_CastRay(bodyId: c.b3BodyId, origin: c.b3Pos, translation: c.b3Vec3, filter: c.b3QueryFilter, maxFraction: f32, bodyTransform: c.b3WorldTransform) c.b3BodyCastResult {
    const world = unlockedWorld(bodyId.world0) orelse return std.mem.zeroes(c.b3BodyCastResult);

    var result = std.mem.zeroes(c.b3BodyCastResult);
    const body = b3GetBodyFullId(world, bodyId);

    // The consistent framing is to center on the ray origin.
    var shapeInput = std.mem.zeroes(c.b3RayCastInput);
    shapeInput.origin = c.b3Vec3_zero;
    shapeInput.translation = translation;
    shapeInput.maxFraction = maxFraction;

    const transform = c.b3ToRelativeTransform(bodyTransform, origin);

    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;

        if (c.b3ShouldQueryCollide(&shape.filter, &filter) == false) {
            continue;
        }

        const shapeOutput = c.b3RayCastShape(shape, transform, &shapeInput);

        if (shapeOutput.hit == false) {
            continue;
        }

        if (shapeOutput.fraction > shapeInput.maxFraction) {
            continue;
        }

        result = castResult(bodyId.world0, shape, origin, shapeOutput);

        shapeInput.maxFraction = shapeOutput.fraction;
    }

    return result;
}

pub export fn b3Body_CastShape(bodyId: c.b3BodyId, origin: c.b3Pos, proxy: *const c.b3ShapeProxy, translation: c.b3Vec3, filter: c.b3QueryFilter, maxFraction: f32, canEncroach: bool, bodyTransform: c.b3WorldTransform) c.b3BodyCastResult {
    const world = unlockedWorld(bodyId.world0) orelse return std.mem.zeroes(c.b3BodyCastResult);

    var result = std.mem.zeroes(c.b3BodyCastResult);
    const body = b3GetBodyFullId(world, bodyId);

    const transform = c.b3ToRelativeTransform(bodyTransform, origin);

    var shapeInput = std.mem.zeroes(c.b3ShapeCastInput);
    shapeInput.proxy = proxy.*;
    shapeInput.translation = translation;
    shapeInput.maxFraction = maxFraction;
    shapeInput.canEncroach = canEncroach;

    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;

        if (c.b3ShouldQueryCollide(&shape.filter, &filter) == false) {
            continue;
        }

        const shapeOutput = c.b3ShapeCastShape(shape, transform, &shapeInput);

        if (shapeOutput.hit == false) {
            continue;
        }

        if (shapeOutput.fraction > shapeInput.maxFraction) {
            continue;
        }

        result = castResult(bodyId.world0, shape, origin, shapeOutput);

        shapeInput.maxFraction = shapeOutput.fraction;
    }

    return result;
}

pub export fn b3Body_OverlapShape(bodyId: c.b3BodyId, origin: c.b3Pos, proxy: *const c.b3ShapeProxy, filter: c.b3QueryFilter, bodyTransform: c.b3WorldTransform) bool {
    const world = unlockedWorld(bodyId.world0) orelse return false;

    const body = b3GetBodyFullId(world, bodyId);
    const transform = c.b3ToRelativeTransform(bodyTransform, origin);

    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;

        if (c.b3ShouldQueryCollide(&shape.filter, &filter) == false) {
            continue;
        }

        const overlaps = c.b3OverlapShape(shape, transform, proxy);
        if (overlaps) {
            return true;
        }
    }

    return false;
}

pub export fn b3Body_CollideMover(bodyId: c.b3BodyId, bodyPlanes: [*c]c.b3BodyPlaneResult, planeCapacity: c_int, origin: c.b3Pos, mover: *const c.b3Capsule, filter: c.b3QueryFilter, bodyTransform: c.b3WorldTransform) c_int {
    const world = unlockedWorld(bodyId.world0) orelse return 0;

    if (planeCapacity == 0) {
        return 0;
    }

    var resultCount: c_int = 0;
    const body = b3GetBodyFullId(world, bodyId);

    const transform = c.b3ToRelativeTransform(bodyTransform, origin);

    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;

        if (c.b3ShouldQueryCollide(&shape.filter, &filter) == false) {
            continue;
        }

        if (!isConvexMoverTarget(shape.type)) {
            continue;
        }

        var plane: c.b3PlaneResult = undefined;
        const count = c.b3CollideMover(&plane, 1, shape, transform, mover);

        if (count > 0) {
            const id: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = bodyId.world0, .generation = shape.generation };
            bodyPlanes[@intCast(resultCount)] = .{ .shapeId = id, .result = plane };
            resultCount += 1;
            if (resultCount == planeCapacity) {
                return resultCount;
            }
        }
    }

    return resultCount;
}

pub export fn b3Body_TimeOfImpactMover(bodyId: c.b3BodyId, origin: c.b3Pos, mover: *const c.b3Capsule, moverTranslation: c.b3Vec3, filter: c.b3QueryFilter, bodyTransform1: c.b3WorldTransform, bodyTransform2: c.b3WorldTransform) c.b3BodyTOIResult {
    var result = std.mem.zeroes(c.b3BodyTOIResult);
    result.fraction = 1.0;

    const world = unlockedWorld(bodyId.world0) orelse return result;

    const xf1 = c.b3ToRelativeTransform(bodyTransform1, origin);
    const xf2 = c.b3ToRelativeTransform(bodyTransform2, origin);

    const body = b3GetBodyFullId(world, bodyId);
    const bodySim = b3GetBodySim(world, body);
    const localCenter = bodySim.localCenter;

    const capsulePoints = [2]c.b3Vec3{ mover.center1, mover.center2 };
    var input = std.mem.zeroes(c.b3TOIInput);
    input.proxyB = .{
        .points = &capsulePoints,
        .count = 2,
        .radius = mover.radius,
    };
    input.sweepA.c1 = c.b3TransformPoint(xf1, localCenter);
    input.sweepA.c2 = c.b3TransformPoint(xf2, localCenter);
    input.sweepA.q1 = bodyTransform1.q;
    input.sweepA.q2 = bodyTransform2.q;
    input.sweepA.localCenter = localCenter;

    input.sweepB.c1 = c.b3Vec3_zero;
    input.sweepB.c2 = moverTranslation;
    input.sweepB.q1 = c.b3Quat_identity;
    input.sweepB.q2 = c.b3Quat_identity;
    input.sweepB.localCenter = c.b3Vec3_zero;

    input.maxFraction = 1.0;

    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;

        if (c.b3ShouldQueryCollide(&shape.filter, &filter) == false) {
            continue;
        }

        if (!isConvexMoverTarget(shape.type)) {
            continue;
        }

        input.proxyA = c.b3MakeShapeProxy(shape);

        const output = c.b3TimeOfImpact(&input);
        validate(output.state != c.b3_toiStateUnknown);

        // Mimic behavior in b3ContinuousQueryCallback. Ignore shapes that initially overlap.
        if (0.0 < output.fraction and output.fraction < result.fraction) {
            input.maxFraction = output.fraction;

            result.point = c.b3OffsetPos(origin, output.point);
            result.normal = output.normal;
            result.fraction = output.fraction;
            result.shapeId = .{
                .index1 = shape.id + 1,
                .world0 = world.worldId,
                .generation = shape.generation,
            };
        }
    }

    return result;
}

/// This computes the deviation of the principal inertia values without computing eigenvalues.
/// It computes:
/// ((I1 - I2)^2 + (I1 - I3)^2 + (I2 - I3)^2) / (I1^2 + I2^2 + I3^2)
/// https://en.wikipedia.org/wiki/Cauchy_stress_tensor#Stress_deviator_tensor
fn updateIsotropicInertia(world: *c.b3World, body: *c.b3Body, bodySim: *c.b3BodySim) void {
    const inertia = bodySim.inertia;
    const mean = (inertia.cx.x + inertia.cy.y + inertia.cz.z) / 3.0;
    const dx = inertia.cx.x - mean;
    const dy = inertia.cy.y - mean;
    const dz = inertia.cz.z - mean;
    const offDiagonal = inertia.cy.x * inertia.cy.x + inertia.cz.x * inertia.cz.x + inertia.cz.y * inertia.cz.y;

    // This is the square of the Frobenius matrix norm.
    // https://en.wikipedia.org/wiki/Matrix_norm
    const deviation = dx * dx + dy * dy + dz * dz + 2.0 * offDiagonal;

    const tolerance = world.isotropicInertiaTolerance;

    const fixedRotation = (body.flags & bits(c.b3_fixedRotation)) != 0;
    if (fixedRotation == false and 2.0 * deviation > 3.0 * tolerance * tolerance * mean * mean) {
        body.flags |= bits(c.b3_enableGyroscopicTorque);
    } else {
        body.flags &= ~bits(c.b3_enableGyroscopicTorque);
    }

    b3SyncBodyFlags(world, body);
}

fn updateInverseInertia(bodySim: *c.b3BodySim) void {
    const det = c.b3Det(bodySim.inertia);
    base.assert(det >= 0.0);

    if (det > 0.0 and (bodySim.flags & bits(c.b3_fixedRotation)) == 0) {
        // This call is faster than b3Invert
        bodySim.invInertiaLocal = c.b3InvertT(bodySim.inertia);

        const rotationMatrix = c.b3MakeMatrixFromQuat(bodySim.transform.q);
        bodySim.invInertiaWorld = c.b3MulMM(c.b3MulMM(rotationMatrix, bodySim.invInertiaLocal), c.b3Transpose(rotationMatrix));
    } else {
        bodySim.invInertiaLocal = c.b3Mat3_zero;
        bodySim.invInertiaWorld = c.b3Mat3_zero;
    }
}

pub export fn b3UpdateBodyMassData(world: *c.b3World, body: *c.b3Body) void {
    const bodySim = b3GetBodySim(world, body);

    // Mass is no longer dirty
    body.flags &= ~bits(c.b3_dirtyMass);
    body.flags &= ~bits(c.b3_enableGyroscopicTorque);
    b3SyncBodyFlags(world, body);

    // Compute mass data from shapes. Each shape has its own density.
    body.mass = 0.0;
    bodySim.inertia = c.b3Mat3_zero;
    bodySim.invMass = 0.0;
    bodySim.invInertiaLocal = c.b3Mat3_zero;
    bodySim.invInertiaWorld = c.b3Mat3_zero;
    bodySim.localCenter = c.b3Vec3_zero;
    bodySim.minExtent = huge();
    bodySim.maxExtent = c.b3Vec3_zero;

    if (body.headShapeId == c.B3_NULL_INDEX) {
        return;
    }

    // Static and kinematic sims have zero mass.
    if (body.type != c.b3_dynamicBody) {
        bodySim.center = bodySim.transform.p;
        bodySim.center0 = bodySim.center;

        // Need extents for kinematic bodies for sleeping to work correctly.
        if (body.type == c.b3_kinematicBody) {
            var shapeId = body.headShapeId;
            while (shapeId != c.B3_NULL_INDEX) {
                const s = array.get(&world.shapes, shapeId);

                const extent = c.b3ComputeShapeExtent(s, c.b3Vec3_zero);
                bodySim.minExtent = c.b3MinFloat(bodySim.minExtent, extent.minExtent);
                bodySim.maxExtent = c.b3Max(bodySim.maxExtent, extent.maxExtent);

                shapeId = s.nextShapeId;
            }
        }

        return;
    }

    const shapeCount = body.shapeCount;
    const masses: [*]c.b3MassData = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, @intCast(@as(usize, @intCast(shapeCount)) * @sizeOf(c.b3MassData)), "mass data").?));

    // Accumulate mass over all shapes.
    var localCenter = c.b3Vec3_zero;
    var shapeId = body.headShapeId;
    var shapeIndex: usize = 0;
    while (shapeId != c.B3_NULL_INDEX) {
        const s = array.get(&world.shapes, shapeId);
        shapeId = s.nextShapeId;

        if (s.density == 0.0) {
            masses[shapeIndex] = std.mem.zeroes(c.b3MassData);
            shapeIndex += 1;
            continue;
        }

        const massData = c.b3ComputeShapeMass(s);
        body.mass += massData.mass;
        localCenter = c.b3MulAdd(localCenter, massData.mass, massData.center);

        masses[shapeIndex] = massData;
        shapeIndex += 1;
    }

    // Compute center of mass.
    if (body.mass > 0.0) {
        bodySim.invMass = 1.0 / body.mass;
        localCenter = c.b3MulSV(bodySim.invMass, localCenter);
    }

    // Second loop to accumulate the rotational inertia about the center of mass
    for (masses[0..@intCast(shapeCount)]) |massData| {
        if (massData.mass == 0.0) {
            continue;
        }

        // Shift to center of mass. This is safe because it can only increase.
        const offset = c.b3Sub(localCenter, massData.center);
        const inertia = c.b3AddMM(massData.inertia, c.b3Steiner(massData.mass, offset));
        bodySim.inertia = c.b3AddMM(bodySim.inertia, inertia);
    }

    c.b3StackFree(&world.stack, masses);

    updateInverseInertia(bodySim);

    // Move center of mass.
    const oldCenter = bodySim.center;
    bodySim.localCenter = localCenter;
    bodySim.center = c.b3TransformWorldPoint(bodySim.transform, bodySim.localCenter);
    bodySim.center0 = bodySim.center;

    // Update center of mass velocity
    if (b3GetBodyState(world, body)) |state| {
        const deltaLinear = c.b3Cross(state.angularVelocity, c.b3SubPos(bodySim.center, oldCenter));
        state.linearVelocity = c.b3Add(state.linearVelocity, deltaLinear);
    }

    // Compute body extents relative to center of mass
    shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const s = array.get(&world.shapes, shapeId);

        const extent = c.b3ComputeShapeExtent(s, localCenter);
        bodySim.minExtent = c.b3MinFloat(bodySim.minExtent, extent.minExtent);
        bodySim.maxExtent = c.b3Max(bodySim.maxExtent, extent.maxExtent);

        shapeId = s.nextShapeId;
    }

    // When the center of mass changes, any cached contact manifold becomes invalid.
    var edgeKey = body.headContactKey;
    while (edgeKey != c.B3_NULL_INDEX) {
        const contactId = edgeKey >> 1;
        const edgeIndex = edgeKey & 1;

        const contact = array.get(&world.contacts, contactId);
        contact.flags &= ~bits(c.b3_relativeTransformValid);

        edgeKey = contact.edges[@intCast(edgeIndex)].nextKey;
    }

    updateIsotropicInertia(world, body, bodySim);
}

/// The world and body behind a body id, as most of the b3Body_ API starts.
fn worldBody(bodyId: c.b3BodyId) struct { *c.b3World, *c.b3Body } {
    const world: *c.b3World = c.b3GetWorld(bodyId.world0);
    return .{ world, b3GetBodyFullId(world, bodyId) };
}

pub export fn b3Body_GetPosition(bodyId: c.b3BodyId) c.b3Pos {
    const world, const body = worldBody(bodyId);
    const transform = b3GetBodyTransformQuick(world, body);
    return transform.p;
}

pub export fn b3Body_GetRotation(bodyId: c.b3BodyId) c.b3Quat {
    const world, const body = worldBody(bodyId);
    const transform = b3GetBodyTransformQuick(world, body);
    return transform.q;
}

pub export fn b3Body_GetTransform(bodyId: c.b3BodyId) c.b3WorldTransform {
    const world, const body = worldBody(bodyId);
    return b3GetBodyTransformQuick(world, body);
}

pub export fn b3Body_GetLocalPoint(bodyId: c.b3BodyId, worldPoint: c.b3Pos) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    const transform = b3GetBodyTransformQuick(world, body);
    return c.b3InvTransformWorldPoint(transform, worldPoint);
}

pub export fn b3Body_GetWorldPoint(bodyId: c.b3BodyId, localPoint: c.b3Vec3) c.b3Pos {
    const world, const body = worldBody(bodyId);
    const transform = b3GetBodyTransformQuick(world, body);
    return c.b3TransformWorldPoint(transform, localPoint);
}

pub export fn b3Body_GetLocalVector(bodyId: c.b3BodyId, worldVector: c.b3Vec3) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    const transform = b3GetBodyTransformQuick(world, body);
    return c.b3InvRotateVector(transform.q, worldVector);
}

pub export fn b3Body_GetWorldVector(bodyId: c.b3BodyId, localVector: c.b3Vec3) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    const transform = b3GetBodyTransformQuick(world, body);
    return c.b3RotateVector(transform.q, localVector);
}

pub export fn b3Body_SetTransform(bodyId: c.b3BodyId, position: c.b3Pos, rotation: c.b3Quat) void {
    const func = "b3Body_SetTransform";
    if (!checkInput(c.b3IsValidPosition(position), "b3IsValidPosition( position )", func)) return;
    if (!checkInput(c.b3IsValidQuat(rotation), "b3IsValidQuat( rotation )", func)) return;
    base.assert(c.b3Body_IsValid(bodyId));
    const world: *c.b3World = c.b3GetWorld(bodyId.world0);
    base.assert(world.locked == false);

    rec(world, "BodySetTransform", .{ .body = bodyId, .position = position, .rotation = rotation });

    const body = b3GetBodyFullId(world, bodyId);
    const bodySim = b3GetBodySim(world, body);

    bodySim.transform.p = position;
    bodySim.transform.q = rotation;
    bodySim.center = c.b3TransformWorldPoint(bodySim.transform, bodySim.localCenter);

    const rotationMatrix = c.b3MakeMatrixFromQuat(bodySim.transform.q);
    bodySim.invInertiaWorld = c.b3MulMM(c.b3MulMM(rotationMatrix, bodySim.invInertiaLocal), c.b3Transpose(rotationMatrix));

    bodySim.rotation0 = bodySim.transform.q;
    bodySim.center0 = bodySim.center;

    const broadPhase = &world.broadPhase;

    const transform = bodySim.transform;
    const speculative = speculativeDistance();

    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        const aabb = c.b3ComputeFatShapeAABB(shape, transform, speculative);
        shape.aabb = aabb;

        const shapeFatAABB: *c.b3AABB = world.fatAABBs.data + @as(usize, @intCast(shapeId));
        if (c.b3AABB_Contains(shapeFatAABB.*, aabb) == false) {
            const fatAABB = c.b3AABB_Inflate(aabb, shape.aabbMargin);
            shapeFatAABB.* = fatAABB;

            // The body could be disabled
            if (shape.proxyKey != c.B3_NULL_INDEX) {
                c.b3BroadPhase_MoveProxy(broadPhase, shape.proxyKey, fatAABB);
            }
        }

        shapeId = shape.nextShapeId;
    }
}

pub export fn b3Body_GetLinearVelocity(bodyId: c.b3BodyId) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    if (b3GetBodyState(world, body)) |state| {
        return state.linearVelocity;
    }
    return c.b3Vec3_zero;
}

pub export fn b3Body_GetAngularVelocity(bodyId: c.b3BodyId) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    if (b3GetBodyState(world, body)) |state| {
        return state.angularVelocity;
    }
    return c.b3Vec3_zero;
}

pub export fn b3Body_SetLinearVelocity(bodyId: c.b3BodyId, linearVelocity: c.b3Vec3) void {
    if (!checkInput(c.b3IsValidVec3(linearVelocity), "b3IsValidVec3( linearVelocity )", "b3Body_SetLinearVelocity")) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodySetLinearVelocity", .{ .body = bodyId, .v = linearVelocity });

    const body = b3GetBodyFullId(world, bodyId);

    if (body.type == c.b3_staticBody) {
        return;
    }

    if (c.b3LengthSquared(linearVelocity) > 0.0) {
        _ = b3WakeBodyWithLock(world, body);
    }

    const state = b3GetBodyState(world, body) orelse return;

    state.linearVelocity = linearVelocity;
}

pub export fn b3Body_SetAngularVelocity(bodyId: c.b3BodyId, angularVelocity: c.b3Vec3) void {
    if (!checkInput(c.b3IsValidVec3(angularVelocity), "b3IsValidVec3( angularVelocity )", "b3Body_SetAngularVelocity")) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodySetAngularVelocity", .{ .body = bodyId, .w = angularVelocity });

    const body = b3GetBodyFullId(world, bodyId);

    if (body.type == c.b3_staticBody) {
        return;
    }

    const w = if ((body.flags & bits(c.b3_fixedRotation)) != 0) c.b3Vec3_zero else angularVelocity;

    if (c.b3LengthSquared(w) != 0.0) {
        _ = b3WakeBodyWithLock(world, body);
    }

    const state = b3GetBodyState(world, body) orelse return;

    state.angularVelocity = w;
}

pub export fn b3Body_SetTargetTransform(bodyId: c.b3BodyId, target: c.b3WorldTransform, timeStep: f32, wake: bool) void {
    const func = "b3Body_SetTargetTransform";
    if (!checkInput(c.b3IsValidWorldTransform(target), "b3IsValidWorldTransform( target )", func)) return;
    if (!checkInput(c.b3IsValidFloat(timeStep), "b3IsValidFloat( timeStep )", func)) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodySetTargetTransform", .{ .body = bodyId, .target = target, .timeStep = timeStep, .wake = wake });

    const body = b3GetBodyFullId(world, bodyId);

    if (body.setIndex == c.b3_disabledSet) {
        return;
    }

    if (body.type == c.b3_staticBody or timeStep <= 0.0) {
        return;
    }

    if (body.setIndex != c.b3_awakeSet and wake == false) {
        return;
    }

    const sim = b3GetBodySim(world, body);

    // Compute linear velocity. The center difference is taken in world precision then demoted.
    const center1 = sim.center;
    const center2 = c.b3TransformWorldPoint(target, sim.localCenter);
    const invTimeStep = 1.0 / timeStep;
    const linearVelocity = c.b3MulSV(invTimeStep, c.b3SubPos(center2, center1));

    // Compute angular velocity:
    // q' = 0.5 * w * q
    // <~> ( q2 - q1 ) / dt =  0.5 * w * q1
    // <=> w = 2 * ( q2 - q1 ) * Conjugate( q1 ) / dt
    const q1 = sim.transform.q;
    var q2 = target.q;

    // Use the shortest arc quaternion
    if (c.b3DotQuat(q1, q2) < 0.0) {
        q2 = c.b3NegateQuat(q2);
    }

    const dq: c.b3Quat = .{ .v = c.b3Sub(q2.v, q1.v), .s = q2.s - q1.s };
    const omega = c.b3MulQuat(dq, c.b3Conjugate(q1));
    var angularVelocity = c.b3MulSV(2.0 * invTimeStep, omega.v);

    if ((body.flags & bits(c.b3_fixedRotation)) != 0) {
        angularVelocity = c.b3Vec3_zero;
    }

    // Early out if the body is asleep already and the desired movement is small
    if (body.setIndex != c.b3_awakeSet) {
        const maxVelocity = c.b3Length(linearVelocity) + c.b3Length(c.b3Mul(angularVelocity, sim.maxExtent));

        // Return if velocity would be sleepy
        if (maxVelocity < body.sleepThreshold) {
            return;
        }

        // Must wake for state to exist
        _ = b3WakeBodyWithLock(world, body);
    }

    base.assert(body.setIndex == c.b3_awakeSet);

    const state = b3GetBodyState(world, body).?;
    state.linearVelocity = linearVelocity;
    state.angularVelocity = angularVelocity;
}

pub export fn b3Body_GetLocalPointVelocity(bodyId: c.b3BodyId, localPoint: c.b3Vec3) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    const state = b3GetBodyState(world, body) orelse return c.b3Vec3_zero;

    const set = c.b3GetSolverSet(world, body.setIndex);
    const bodySim = array.get(&set.*.bodySims, body.localIndex);

    const r = c.b3RotateVector(bodySim.transform.q, c.b3Sub(localPoint, bodySim.localCenter));
    const v = c.b3Add(state.linearVelocity, c.b3Cross(state.angularVelocity, r));
    return v;
}

pub export fn b3Body_GetWorldPointVelocity(bodyId: c.b3BodyId, worldPoint: c.b3Pos) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    const state = b3GetBodyState(world, body) orelse return c.b3Vec3_zero;

    const set = c.b3GetSolverSet(world, body.setIndex);
    const bodySim = array.get(&set.*.bodySims, body.localIndex);

    const r = c.b3SubPos(worldPoint, bodySim.center);
    const v = c.b3Add(state.linearVelocity, c.b3Cross(state.angularVelocity, r));
    return v;
}

pub export fn b3Body_ApplyForce(bodyId: c.b3BodyId, force: c.b3Vec3, point: c.b3Pos, wake: bool) void {
    const func = "b3Body_ApplyForce";
    if (!checkInput(c.b3IsValidVec3(force), "b3IsValidVec3( force )", func)) return;
    if (!checkInput(c.b3IsValidPosition(point), "b3IsValidPosition( point )", func)) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodyApplyForce", .{ .body = bodyId, .force = force, .point = point, .wake = wake });

    const body = b3GetBodyFullId(world, bodyId);

    if (wake and body.setIndex >= c.b3_firstSleepingSet) {
        _ = b3WakeBodyWithLock(world, body);
    }

    if (body.setIndex == c.b3_awakeSet) {
        const bodySim = b3GetBodySim(world, body);
        bodySim.force = c.b3Add(bodySim.force, force);
        bodySim.torque = c.b3Add(bodySim.torque, c.b3Cross(c.b3SubPos(point, bodySim.center), force));
    }
}

pub export fn b3Body_ApplyForceToCenter(bodyId: c.b3BodyId, force: c.b3Vec3, wake: bool) void {
    if (!checkInput(c.b3IsValidVec3(force), "b3IsValidVec3( force )", "b3Body_ApplyForceToCenter")) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodyApplyForceToCenter", .{ .body = bodyId, .force = force, .wake = wake });

    const body = b3GetBodyFullId(world, bodyId);

    if (wake and body.setIndex >= c.b3_firstSleepingSet) {
        _ = b3WakeBodyWithLock(world, body);
    }

    if (body.setIndex == c.b3_awakeSet) {
        const bodySim = b3GetBodySim(world, body);
        bodySim.force = c.b3Add(bodySim.force, force);
    }
}

pub export fn b3Body_ApplyTorque(bodyId: c.b3BodyId, torque: c.b3Vec3, wake: bool) void {
    if (!checkInput(c.b3IsValidVec3(torque), "b3IsValidVec3( torque )", "b3Body_ApplyTorque")) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodyApplyTorque", .{ .body = bodyId, .torque = torque, .wake = wake });

    const body = b3GetBodyFullId(world, bodyId);

    if (wake and body.setIndex >= c.b3_firstSleepingSet) {
        _ = b3WakeBodyWithLock(world, body);
    }

    if (body.setIndex == c.b3_awakeSet) {
        const bodySim = b3GetBodySim(world, body);
        bodySim.torque = c.b3Add(bodySim.torque, torque);
    }
}

pub export fn b3Body_ApplyLinearImpulse(bodyId: c.b3BodyId, impulse: c.b3Vec3, point: c.b3Pos, wake: bool) void {
    const func = "b3Body_ApplyLinearImpulse";
    if (!checkInput(c.b3IsValidVec3(impulse), "b3IsValidVec3( impulse )", func)) return;
    if (!checkInput(c.b3IsValidPosition(point), "b3IsValidPosition( point )", func)) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodyApplyLinearImpulse", .{ .body = bodyId, .impulse = impulse, .point = point, .wake = wake });

    const body = b3GetBodyFullId(world, bodyId);

    if (wake and body.setIndex >= c.b3_firstSleepingSet) {
        _ = b3WakeBodyWithLock(world, body);
    }

    if (body.setIndex == c.b3_awakeSet) {
        const localIndex = body.localIndex;
        const set = c.b3GetSolverSet(world, c.b3_awakeSet);
        const state = array.get(&set.*.bodyStates, localIndex);
        const bodySim = array.get(&set.*.bodySims, localIndex);

        state.linearVelocity = c.b3MulAdd(state.linearVelocity, bodySim.invMass, impulse);

        const maxLinearSpeed = world.maxLinearSpeed;
        if (c.b3LengthSquared(state.linearVelocity) > maxLinearSpeed * maxLinearSpeed) {
            state.linearVelocity = c.b3MulSV(maxLinearSpeed, c.b3Normalize(state.linearVelocity));
        }

        const delta = c.b3MulMV(bodySim.invInertiaWorld, c.b3Cross(c.b3SubPos(point, bodySim.center), impulse));
        state.angularVelocity = c.b3Add(state.angularVelocity, delta);
    }
}

pub export fn b3Body_ApplyLinearImpulseToCenter(bodyId: c.b3BodyId, impulse: c.b3Vec3, wake: bool) void {
    if (!checkInput(c.b3IsValidVec3(impulse), "b3IsValidVec3( impulse )", "b3Body_ApplyLinearImpulseToCenter")) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodyApplyLinearImpulseToCenter", .{ .body = bodyId, .impulse = impulse, .wake = wake });

    const body = b3GetBodyFullId(world, bodyId);

    if (wake and body.setIndex >= c.b3_firstSleepingSet) {
        _ = b3WakeBodyWithLock(world, body);
    }

    if (body.setIndex == c.b3_awakeSet) {
        const localIndex = body.localIndex;
        const set = c.b3GetSolverSet(world, c.b3_awakeSet);
        const state = array.get(&set.*.bodyStates, localIndex);
        const bodySim = array.get(&set.*.bodySims, localIndex);
        state.linearVelocity = c.b3MulAdd(state.linearVelocity, bodySim.invMass, impulse);

        const maxLinearSpeed = world.maxLinearSpeed;
        if (c.b3LengthSquared(state.linearVelocity) > maxLinearSpeed * maxLinearSpeed) {
            state.linearVelocity = c.b3MulSV(maxLinearSpeed, c.b3Normalize(state.linearVelocity));
        }
    }
}

pub export fn b3Body_ApplyAngularImpulse(bodyId: c.b3BodyId, impulse: c.b3Vec3, wake: bool) void {
    if (!checkInput(c.b3IsValidVec3(impulse), "b3IsValidVec3( impulse )", "b3Body_ApplyAngularImpulse")) return;
    base.assert(c.b3Body_IsValid(bodyId));

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodyApplyAngularImpulse", .{ .body = bodyId, .impulse = impulse, .wake = wake });

    const id = bodyId.index1 - 1;
    const body = array.get(&world.bodies, id);
    base.assert(body.generation == bodyId.generation);

    if (wake and body.setIndex >= c.b3_firstSleepingSet) {
        // this will not invalidate body pointer
        _ = b3WakeBodyWithLock(world, body);
    }

    if (body.setIndex == c.b3_awakeSet) {
        const localIndex = body.localIndex;
        const set = c.b3GetSolverSet(world, c.b3_awakeSet);
        const state = array.get(&set.*.bodyStates, localIndex);
        const bodySim = array.get(&set.*.bodySims, localIndex);

        const localImpulse = c.b3InvRotateVector(bodySim.transform.q, impulse);
        const localAngularVelocityDelta = c.b3MulMV(bodySim.invInertiaLocal, localImpulse);
        state.angularVelocity = c.b3Add(state.angularVelocity, c.b3RotateVector(bodySim.transform.q, localAngularVelocityDelta));
    }
}

pub export fn b3Body_GetType(bodyId: c.b3BodyId) c.b3BodyType {
    _, const body = worldBody(bodyId);
    return body.type;
}

/// body->flags with b3_dynamicFlag set for a dynamic type, cleared otherwise.
fn setDynamicFlag(body: *c.b3Body, @"type": c.b3BodyType) void {
    if (@"type" == c.b3_dynamicBody) {
        body.flags |= bits(c.b3_dynamicFlag);
    } else {
        body.flags &= ~bits(c.b3_dynamicFlag);
    }
}

/// This should follow similar steps as you would get destroying and recreating the body, shapes, and joints.
/// Contacts are difficult to preserve because the broad-phase pairs change, so I just destroy them.
/// todo with a bit more effort I could support an option to let the body sleep
///
/// Revised steps:
/// 1 Skip disabled bodies
/// 2 Destroy all contacts on the body
/// 3 Wake the body
/// 4 For all joints attached to the body
///  - wake attached bodies
///  - remove from island
///  - move to static set temporarily
/// 5 Change the body type and transfer the body
/// 6 If the body was static
///   - create an island for the body
///   Else if the body is becoming static
///   - remove it from the island
/// 7 For all joints
///  - if either body is non-static
///    - link into island
///    - transfer to constraint graph
/// 8 For all shapes
///  - Destroy proxy in old tree
///  - Create proxy in new tree
/// Notes:
/// - the implementation below tries to minimize the number of predicates, so some
///   operations may have no effect, such as transferring a joint to the same set
pub export fn b3Body_SetType(bodyId: c.b3BodyId, @"type": c.b3BodyType) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetType", .{ .body = bodyId, .type = @bitCast(@"type") });

    world.locked = true;
    const body = b3GetBodyFullId(world, bodyId);

    const originalType = body.type;
    if (originalType == @"type") {
        world.locked = false;
        return;
    }

    if (@"type" != c.b3_staticBody) {
        var shapeId = body.headShapeId;
        while (shapeId != c.B3_NULL_INDEX) {
            const shape = array.get(&world.shapes, shapeId);
            if (shape.type == c.b3_compoundShape or shape.type == c.b3_heightShape) {
                // Setting the body type is not supported for bodies with compound shapes.
                // As the C does, this leaves world->locked set.
                return;
            }

            shapeId = shape.nextShapeId;
        }
    }

    // Stage 1: skip disabled bodies
    if (body.setIndex == c.b3_disabledSet) {
        // Disabled bodies don't change solver sets or islands when they change type.
        body.type = @"type";

        setDynamicFlag(body, @"type");

        b3SyncBodyFlags(world, body);

        // Body type affects the mass properties
        b3UpdateBodyMassData(world, body);
        world.locked = false;
        return;
    }

    // Stage 2: destroy all contacts but don't wake bodies (because we don't need to)
    const wakeBodies = false;
    destroyBodyContacts(world, body, wakeBodies);

    // Stage 3: wake this body (does nothing if body is static), otherwise it will also wake
    // all bodies in the same sleeping solver set.
    _ = b3WakeBody(world, body);

    // Stage 4: move joints to temporary storage
    const staticSet = c.b3GetSolverSet(world, c.b3_staticSet);

    var jointKey = body.headJointKey;
    while (jointKey != c.B3_NULL_INDEX) {
        const jointId = jointKey >> 1;
        const edgeIndex = jointKey & 1;

        const joint = array.get(&world.joints, jointId);
        jointKey = joint.edges[@intCast(edgeIndex)].nextKey;

        // Joint may be disabled by other body
        if (joint.setIndex == c.b3_disabledSet) {
            continue;
        }

        // Wake attached bodies. The b3WakeBody call above does not wake bodies
        // attached to a static body. But it is necessary because the body may have
        // no joints.
        const bodyA = array.get(&world.bodies, joint.edges[0].bodyId);
        const bodyB = array.get(&world.bodies, joint.edges[1].bodyId);
        _ = b3WakeBody(world, bodyA);
        _ = b3WakeBody(world, bodyB);

        // Remove joint from island
        c.b3UnlinkJoint(world, joint);

        // It is necessary to transfer all joints to the static set
        // so they can be added to the constraint graph below and acquire consistent colors.
        const jointSourceSet = c.b3GetSolverSet(world, joint.setIndex);
        c.b3TransferJoint(world, staticSet, jointSourceSet, joint);
    }

    // Stage 5: change the body type and transfer body
    body.type = @"type";

    setDynamicFlag(body, @"type");

    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    const sourceSet = c.b3GetSolverSet(world, body.setIndex);
    const targetSet = if (@"type" == c.b3_staticBody) staticSet else awakeSet;

    // Transfer body
    c.b3TransferBody(world, targetSet, sourceSet, body);

    // Stage 6: update island participation for the body
    if (originalType == c.b3_staticBody) {
        // Create island for body
        createIslandForBody(world, c.b3_awakeSet, body);
    } else if (@"type" == c.b3_staticBody) {
        // Remove body from island.
        removeBodyFromIsland(world, body);
    }

    // Stage 7: Transfer joints to the target set
    jointKey = body.headJointKey;
    while (jointKey != c.B3_NULL_INDEX) {
        const jointId = jointKey >> 1;
        const edgeIndex = jointKey & 1;

        const joint = array.get(&world.joints, jointId);

        jointKey = joint.edges[@intCast(edgeIndex)].nextKey;

        // Joint may be disabled by other body
        if (joint.setIndex == c.b3_disabledSet) {
            continue;
        }

        // All joints were transferred to the static set in an earlier stage
        base.assert(joint.setIndex == c.b3_staticSet);

        const bodyA = array.get(&world.bodies, joint.edges[0].bodyId);
        const bodyB = array.get(&world.bodies, joint.edges[1].bodyId);
        base.assert(bodyA.setIndex == c.b3_staticSet or bodyA.setIndex == c.b3_awakeSet);
        base.assert(bodyB.setIndex == c.b3_staticSet or bodyB.setIndex == c.b3_awakeSet);

        if (bodyA.type == c.b3_dynamicBody or bodyB.type == c.b3_dynamicBody) {
            c.b3TransferJoint(world, awakeSet, staticSet, joint);
        }
    }

    // Recreate shape proxies in broadphase
    const transform = b3GetBodyTransformQuick(world, body);
    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);

        // Setting the body type is not supported for bodies with compound shapes
        base.assert(shape.type != c.b3_compoundShape);

        shapeId = shape.nextShapeId;
        c.b3DestroyShapeProxy(shape, &world.broadPhase);
        const forcePairCreation = true;
        c.b3CreateShapeProxy(world, shape, @"type", transform, forcePairCreation);
    }

    // Relink all joints
    jointKey = body.headJointKey;
    while (jointKey != c.B3_NULL_INDEX) {
        const jointId = jointKey >> 1;
        const edgeIndex = jointKey & 1;

        const joint = array.get(&world.joints, jointId);
        jointKey = joint.edges[@intCast(edgeIndex)].nextKey;

        const otherEdgeIndex = edgeIndex ^ 1;
        const otherBodyId = joint.edges[@intCast(otherEdgeIndex)].bodyId;
        const otherBody = array.get(&world.bodies, otherBodyId);

        if (otherBody.setIndex == c.b3_disabledSet) {
            continue;
        }

        if (body.type != c.b3_dynamicBody and otherBody.type != c.b3_dynamicBody) {
            continue;
        }

        c.b3LinkJoint(world, joint);
    }

    b3SyncBodyFlags(world, body);

    // Body type affects the mass
    b3UpdateBodyMassData(world, body);

    c.b3ValidateSolverSets(world);
    c.b3ValidateIsland(world, body.islandId);

    world.locked = false;
}

pub export fn b3Body_SetName(bodyId: c.b3BodyId, name: [*c]const u8) void {
    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodySetName", .{ .body = bodyId, .name = name });

    const body = b3GetBodyFullId(world, bodyId);
    body.nameId = c.b3AddName(&world.names, name);
}

pub export fn b3Body_GetName(bodyId: c.b3BodyId) [*c]const u8 {
    const world, const body = worldBody(bodyId);
    return c.b3FindNameWithDefault(&world.names, body.nameId, "");
}

pub export fn b3Body_SetUserData(bodyId: c.b3BodyId, userData: ?*anyopaque) void {
    _, const body = worldBody(bodyId);
    body.userData = userData;
}

pub export fn b3Body_GetUserData(bodyId: c.b3BodyId) ?*anyopaque {
    _, const body = worldBody(bodyId);
    return body.userData;
}

pub export fn b3Body_GetMass(bodyId: c.b3BodyId) f32 {
    _, const body = worldBody(bodyId);
    return body.mass;
}

pub export fn b3Body_GetLocalRotationalInertia(bodyId: c.b3BodyId) c.b3Matrix3 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).inertia;
}

pub export fn b3Body_GetInverseMass(bodyId: c.b3BodyId) f32 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).invMass;
}

pub export fn b3Body_GetWorldInverseRotationalInertia(bodyId: c.b3BodyId) c.b3Matrix3 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).invInertiaWorld;
}

pub export fn b3Body_GetLocalCenter(bodyId: c.b3BodyId) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).localCenter;
}

pub export fn b3Body_GetWorldCenter(bodyId: c.b3BodyId) c.b3Pos {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).center;
}

pub export fn b3Body_SetMassData(bodyId: c.b3BodyId, massData: c.b3MassData) void {
    const func = "b3Body_SetMassData";
    if (!checkInput(c.b3IsValidFloat(massData.mass) and massData.mass >= 0.0, "b3IsValidFloat( massData.mass ) && massData.mass >= 0.0f", func)) return;
    if (!checkInput(c.b3IsValidMatrix3(massData.inertia), "b3IsValidMatrix3( massData.inertia )", func)) return;
    if (!checkInput(c.b3IsValidVec3(massData.center), "b3IsValidVec3( massData.center )", func)) return;

    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetMassData", .{ .body = bodyId, .massData = massData });

    const body = b3GetBodyFullId(world, bodyId);
    const bodySim = b3GetBodySim(world, body);

    // Mass is no longer dirty
    body.flags &= ~bits(c.b3_dirtyMass);
    b3SyncBodyFlags(world, body);

    body.mass = massData.mass;
    bodySim.localCenter = massData.center;

    const oldCenter = bodySim.center;
    const center = c.b3TransformWorldPoint(bodySim.transform, massData.center);
    bodySim.center = center;
    bodySim.center0 = center;
    bodySim.invMass = if (body.mass > 0.0) 1.0 / body.mass else 0.0;
    bodySim.inertia = massData.inertia;

    // Update center of mass velocity
    if (b3GetBodyState(world, body)) |state| {
        const deltaLinear = c.b3Cross(state.angularVelocity, c.b3SubPos(bodySim.center, oldCenter));
        state.linearVelocity = c.b3Add(state.linearVelocity, deltaLinear);
    }

    updateInverseInertia(bodySim);
    updateIsotropicInertia(world, body, bodySim);

    // Update extents using supplied mass center.
    bodySim.minExtent = huge();
    bodySim.maxExtent = c.b3Vec3_zero;
    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const s = array.get(&world.shapes, shapeId);
        const extent = c.b3ComputeShapeExtent(s, massData.center);
        bodySim.minExtent = c.b3MinFloat(bodySim.minExtent, extent.minExtent);
        bodySim.maxExtent = c.b3Max(bodySim.maxExtent, extent.maxExtent);
        shapeId = s.nextShapeId;
    }

    // When the center of mass changes, any cached contact manifold becomes invalid.
    var edgeKey = body.headContactKey;
    while (edgeKey != c.B3_NULL_INDEX) {
        const contactId = edgeKey >> 1;
        const edgeIndex = edgeKey & 1;

        const contact = array.get(&world.contacts, contactId);
        contact.flags &= ~bits(c.b3_relativeTransformValid);

        edgeKey = contact.edges[@intCast(edgeIndex)].nextKey;
    }
}

pub export fn b3Body_GetMassData(bodyId: c.b3BodyId) c.b3MassData {
    const world, const body = worldBody(bodyId);
    const bodySim = b3GetBodySim(world, body);
    return .{ .mass = body.mass, .center = bodySim.localCenter, .inertia = bodySim.inertia };
}

pub export fn b3Body_ApplyMassFromShapes(bodyId: c.b3BodyId) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodyApplyMassFromShapes", .{ .body = bodyId });

    const body = b3GetBodyFullId(world, bodyId);
    b3UpdateBodyMassData(world, body);
}

pub export fn b3Body_SetLinearDamping(bodyId: c.b3BodyId, linearDamping: f32) void {
    if (!checkInput(c.b3IsValidFloat(linearDamping) and linearDamping >= 0.0, "b3IsValidFloat( linearDamping ) && linearDamping >= 0.0f", "b3Body_SetLinearDamping")) return;

    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetLinearDamping", .{ .body = bodyId, .damping = linearDamping });

    const body = b3GetBodyFullId(world, bodyId);
    b3GetBodySim(world, body).linearDamping = linearDamping;
}

pub export fn b3Body_GetLinearDamping(bodyId: c.b3BodyId) f32 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).linearDamping;
}

pub export fn b3Body_SetAngularDamping(bodyId: c.b3BodyId, angularDamping: f32) void {
    if (!checkInput(c.b3IsValidFloat(angularDamping) and angularDamping >= 0.0, "b3IsValidFloat( angularDamping ) && angularDamping >= 0.0f", "b3Body_SetAngularDamping")) return;

    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetAngularDamping", .{ .body = bodyId, .damping = angularDamping });

    const body = b3GetBodyFullId(world, bodyId);
    b3GetBodySim(world, body).angularDamping = angularDamping;
}

pub export fn b3Body_GetAngularDamping(bodyId: c.b3BodyId) f32 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).angularDamping;
}

pub export fn b3Body_SetGravityScale(bodyId: c.b3BodyId, gravityScale: f32) void {
    base.assert(c.b3Body_IsValid(bodyId));
    if (!checkInput(c.b3IsValidFloat(gravityScale), "b3IsValidFloat( gravityScale )", "b3Body_SetGravityScale")) return;

    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetGravityScale", .{ .body = bodyId, .scale = gravityScale });

    const body = b3GetBodyFullId(world, bodyId);
    b3GetBodySim(world, body).gravityScale = gravityScale;
}

pub export fn b3Body_GetGravityScale(bodyId: c.b3BodyId) f32 {
    base.assert(c.b3Body_IsValid(bodyId));
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).gravityScale;
}

pub export fn b3Body_IsAwake(bodyId: c.b3BodyId) bool {
    _, const body = worldBody(bodyId);
    return body.setIndex == c.b3_awakeSet;
}

pub export fn b3Body_SetAwake(bodyId: c.b3BodyId, awake: bool) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetAwake", .{ .body = bodyId, .awake = awake });

    world.locked = true;

    const body = b3GetBodyFullId(world, bodyId);

    if (awake and body.setIndex >= c.b3_firstSleepingSet) {
        _ = b3WakeBody(world, body);
    } else if (awake == false and body.setIndex == c.b3_awakeSet) {
        const island = array.get(&world.islands, body.islandId);
        if (island.constraintRemoveCount > 0) {
            // Must split the island before sleeping. This is expensive.
            c.b3SplitIsland(world, body.islandId);
        }

        _ = c.b3TrySleepIsland(world, body.islandId);
    }

    world.locked = false;
}

pub export fn b3Body_IsEnabled(bodyId: c.b3BodyId) bool {
    _, const body = worldBody(bodyId);
    return body.setIndex != c.b3_disabledSet;
}

pub export fn b3Body_IsSleepEnabled(bodyId: c.b3BodyId) bool {
    _, const body = worldBody(bodyId);
    return (body.flags & bits(c.b3_enableSleep)) == bits(c.b3_enableSleep);
}

pub export fn b3Body_SetSleepThreshold(bodyId: c.b3BodyId, sleepThreshold: f32) void {
    if (!checkInput(c.b3IsValidFloat(sleepThreshold) and sleepThreshold >= 0.0, "b3IsValidFloat( sleepThreshold ) && sleepThreshold >= 0.0f", "b3Body_SetSleepThreshold")) return;

    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodySetSleepThreshold", .{ .body = bodyId, .threshold = sleepThreshold });

    const body = b3GetBodyFullId(world, bodyId);
    body.sleepThreshold = sleepThreshold;
}

pub export fn b3Body_GetSleepThreshold(bodyId: c.b3BodyId) f32 {
    _, const body = worldBody(bodyId);
    return body.sleepThreshold;
}

pub export fn b3Body_SetSafetyFactor(bodyId: c.b3BodyId, safetyFactor: f32) void {
    if (!checkInput(c.b3IsValidFloat(safetyFactor) and safetyFactor >= 0.0, "b3IsValidFloat( safetyFactor ) && safetyFactor >= 0.0f", "b3Body_SetSafetyFactor")) return;

    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetSafetyFactor", .{ .body = bodyId, .value = safetyFactor });

    const body = b3GetBodyFullId(world, bodyId);
    body.safetyFactor = safetyFactor;
}

pub export fn b3Body_GetSafetyFactor(bodyId: c.b3BodyId) f32 {
    _, const body = worldBody(bodyId);
    return body.safetyFactor;
}

pub export fn b3Body_EnableSleep(bodyId: c.b3BodyId, enableSleep: bool) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodyEnableSleep", .{ .body = bodyId, .flag = enableSleep });

    const body = b3GetBodyFullId(world, bodyId);

    const flag = (body.flags & bits(c.b3_enableSleep)) == bits(c.b3_enableSleep);
    if (enableSleep == flag) {
        return;
    }

    world.locked = true;

    body.flags = if (enableSleep) body.flags | bits(c.b3_enableSleep) else body.flags & ~bits(c.b3_enableSleep);
    b3SyncBodyFlags(world, body);

    if (enableSleep == false) {
        _ = b3WakeBody(world, body);
    }

    world.locked = false;
}

/// Disabling a body requires a lot of detailed bookkeeping, but it is a valuable feature.
/// The most challenging aspect that joints may connect to bodies that are not disabled.
pub export fn b3Body_Disable(bodyId: c.b3BodyId) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodyDisable", .{ .body = bodyId });

    world.locked = true;

    const body = b3GetBodyFullId(world, bodyId);
    if (body.setIndex == c.b3_disabledSet) {
        world.locked = false;
        return;
    }

    // Destroy contacts and wake bodies touching this body. This avoid floating bodies.
    // This is necessary even for static bodies.
    const wakeBodies = true;
    destroyBodyContacts(world, body, wakeBodies);

    // The current solver set of the body
    const set = c.b3GetSolverSet(world, body.setIndex);

    // Disabled bodies and connected joints are moved to the disabled set
    const disabledSet = c.b3GetSolverSet(world, c.b3_disabledSet);

    // Unlink joints and transfer them to the disabled set
    var jointKey = body.headJointKey;
    while (jointKey != c.B3_NULL_INDEX) {
        const jointId = jointKey >> 1;
        const edgeIndex = jointKey & 1;

        const joint = array.get(&world.joints, jointId);
        jointKey = joint.edges[@intCast(edgeIndex)].nextKey;

        // joint may already be disabled by other body
        if (joint.setIndex == c.b3_disabledSet) {
            continue;
        }

        base.assert(joint.setIndex == set.*.setIndex or set.*.setIndex == c.b3_staticSet or joint.setIndex == c.b3_staticSet);

        // Remove joint from island
        c.b3UnlinkJoint(world, joint);

        // Transfer joint to disabled set
        const jointSet = c.b3GetSolverSet(world, joint.setIndex);
        c.b3TransferJoint(world, disabledSet, jointSet, joint);
    }

    // Remove shapes from broad-phase
    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;
        c.b3DestroyShapeProxy(shape, &world.broadPhase);
    }

    // Disabled bodies are not in an island. If the island becomes empty it will be destroyed.
    removeBodyFromIsland(world, body);

    // Transfer body sim
    c.b3TransferBody(world, disabledSet, set, body);

    c.b3ValidateConnectivity(world);
    c.b3ValidateSolverSets(world);

    world.locked = false;
}

pub export fn b3Body_Enable(bodyId: c.b3BodyId) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodyEnable", .{ .body = bodyId });

    const body = b3GetBodyFullId(world, bodyId);
    if (body.setIndex != c.b3_disabledSet) {
        return;
    }

    const disabledSet = c.b3GetSolverSet(world, c.b3_disabledSet);
    const setId: c_int = if (body.type == c.b3_staticBody) c.b3_staticSet else c.b3_awakeSet;
    const targetSet = c.b3GetSolverSet(world, setId);

    c.b3TransferBody(world, targetSet, disabledSet, body);

    const transform = b3GetBodyTransformQuick(world, body);

    // Add shapes to broad-phase
    const proxyType = body.type;
    const forcePairCreation = true;
    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        shapeId = shape.nextShapeId;

        c.b3CreateShapeProxy(world, shape, proxyType, transform, forcePairCreation);
    }

    if (setId != c.b3_staticSet) {
        createIslandForBody(world, setId, body);
    }

    // Transfer joints. If the other body is disabled, don't transfer.
    // If the other body is sleeping, wake it.
    var jointKey = body.headJointKey;
    while (jointKey != c.B3_NULL_INDEX) {
        const jointId = jointKey >> 1;
        const edgeIndex = jointKey & 1;

        const joint = array.get(&world.joints, jointId);
        base.assert(joint.setIndex == c.b3_disabledSet);
        base.assert(joint.islandId == c.B3_NULL_INDEX);

        jointKey = joint.edges[@intCast(edgeIndex)].nextKey;

        const bodyA = array.get(&world.bodies, joint.edges[0].bodyId);
        const bodyB = array.get(&world.bodies, joint.edges[1].bodyId);

        if (bodyA.setIndex == c.b3_disabledSet or bodyB.setIndex == c.b3_disabledSet) {
            // one body is still disabled
            continue;
        }

        // Transfer joint first
        var jointSetId: c_int = undefined;
        if (bodyA.type != c.b3_dynamicBody and bodyB.type != c.b3_dynamicBody) {
            jointSetId = c.b3_staticSet;
        } else if (bodyA.setIndex == c.b3_staticSet) {
            jointSetId = bodyB.setIndex;
        } else {
            jointSetId = bodyA.setIndex;
        }

        const jointSet = c.b3GetSolverSet(world, jointSetId);
        c.b3TransferJoint(world, jointSet, disabledSet, joint);

        // Now that the joint is in the correct set, I can link the joint in the island.
        if (jointSetId != c.b3_staticSet) {
            c.b3LinkJoint(world, joint);
        }
    }

    c.b3ValidateSolverSets(world);
}

pub export fn b3Body_SetFixedRotation(bodyId: c.b3BodyId, flag: bool) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetFixedRotation", .{ .body = bodyId, .flag = flag });

    const body = b3GetBodyFullId(world, bodyId);
    const fixedRotation = (body.flags & bits(c.b3_fixedRotation)) != 0;
    if (fixedRotation == flag) {
        return;
    }

    if (flag) {
        body.flags |= bits(c.b3_fixedRotation);
    } else {
        body.flags &= ~bits(c.b3_fixedRotation);
    }

    b3SyncBodyFlags(world, body);

    if (b3GetBodyState(world, body)) |state| {
        if (flag) state.angularVelocity = c.b3Vec3_zero;
    }

    const bodySim = b3GetBodySim(world, body);
    updateInverseInertia(bodySim);
    updateIsotropicInertia(world, body, bodySim);
}

pub export fn b3Body_IsFixedRotation(bodyId: c.b3BodyId) bool {
    _, const body = worldBody(bodyId);
    return (body.flags & bits(c.b3_fixedRotation)) != 0;
}

/// The body of b3Body_SetBullet, AllowFastRotation and EnableContactRecycling:
/// set or clear one body flag and sync it when it changes.
fn setBodyFlag(world: *c.b3World, bodyId: c.b3BodyId, bodyFlag: c_int, flag: bool) void {
    const newFlag = flagIf(flag, bodyFlag);

    const body = b3GetBodyFullId(world, bodyId);
    if ((body.flags & bits(bodyFlag)) == newFlag) {
        return;
    }

    body.flags &= ~bits(bodyFlag);
    body.flags |= newFlag;

    b3SyncBodyFlags(world, body);
}

pub export fn b3Body_SetBullet(bodyId: c.b3BodyId, flag: bool) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodySetBullet", .{ .body = bodyId, .flag = flag });

    setBodyFlag(world, bodyId, c.b3_isBullet, flag);
}

pub export fn b3Body_IsBullet(bodyId: c.b3BodyId) bool {
    _, const body = worldBody(bodyId);
    return (body.flags & bits(c.b3_isBullet)) != 0;
}

pub export fn b3Body_AllowFastRotation(bodyId: c.b3BodyId, flag: bool) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodyAllowFastRotation", .{ .body = bodyId, .flag = flag });

    setBodyFlag(world, bodyId, c.b3_allowFastRotation, flag);
}

pub export fn b3Body_IsFastRotationAllowed(bodyId: c.b3BodyId) bool {
    _, const body = worldBody(bodyId);
    return (body.flags & bits(c.b3_allowFastRotation)) != 0;
}

pub export fn b3Body_EnableContactRecycling(bodyId: c.b3BodyId, flag: bool) void {
    const world = unlockedWorld(bodyId.world0) orelse return;

    rec(world, "BodyEnableContactRecycling", .{ .body = bodyId, .flag = flag });

    setBodyFlag(world, bodyId, c.b3_enableContactRecycling, flag);
}

pub export fn b3Body_IsContactRecyclingEnabled(bodyId: c.b3BodyId) bool {
    _, const body = worldBody(bodyId);
    return (body.flags & bits(c.b3_enableContactRecycling)) != 0;
}

pub export fn b3Body_EnableHitEvents(bodyId: c.b3BodyId, flag: bool) void {
    const world: *c.b3World = c.b3GetWorld(bodyId.world0);

    rec(world, "BodyEnableHitEvents", .{ .body = bodyId, .flag = flag });

    const body = b3GetBodyFullId(world, bodyId);
    var shapeId = body.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const shape = array.get(&world.shapes, shapeId);
        const hitEvents: u8 = c.b3_enableHitEvents;
        shape.flags = if (flag) shape.flags | hitEvents else shape.flags & ~hitEvents;
        shapeId = shape.nextShapeId;
    }
}

pub export fn b3Body_GetWorld(bodyId: c.b3BodyId) c.b3WorldId {
    const world: *c.b3World = c.b3GetWorld(bodyId.world0);
    return .{ .index1 = bodyId.world0 +% 1, .generation = world.generation };
}

pub export fn b3Body_GetShapeCount(bodyId: c.b3BodyId) c_int {
    _, const body = worldBody(bodyId);
    return body.shapeCount;
}

pub export fn b3Body_GetShapes(bodyId: c.b3BodyId, shapeArray: [*c]c.b3ShapeId, capacity: c_int) c_int {
    const world, const body = worldBody(bodyId);
    var shapeId = body.headShapeId;
    var shapeCount: c_int = 0;
    while (shapeId != c.B3_NULL_INDEX and shapeCount < capacity) {
        const shape = array.get(&world.shapes, shapeId);
        const id: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = bodyId.world0, .generation = shape.generation };
        shapeArray[@intCast(shapeCount)] = id;
        shapeCount += 1;

        shapeId = shape.nextShapeId;
    }

    return shapeCount;
}

pub export fn b3Body_GetJointCount(bodyId: c.b3BodyId) c_int {
    _, const body = worldBody(bodyId);
    return body.jointCount;
}

pub export fn b3Body_GetJoints(bodyId: c.b3BodyId, jointArray: [*c]c.b3JointId, capacity: c_int) c_int {
    const world, const body = worldBody(bodyId);
    var jointKey = body.headJointKey;

    var jointCount: c_int = 0;
    while (jointKey != c.B3_NULL_INDEX and jointCount < capacity) {
        const jointId = jointKey >> 1;
        const edgeIndex = jointKey & 1;

        const joint = array.get(&world.joints, jointId);

        const id: c.b3JointId = .{ .index1 = jointId + 1, .world0 = bodyId.world0, .generation = joint.generation };
        jointArray[@intCast(jointCount)] = id;
        jointCount += 1;

        jointKey = joint.edges[@intCast(edgeIndex)].nextKey;
    }

    return jointCount;
}

pub export fn b3ShouldBodiesCollide(world: *c.b3World, bodyA: *c.b3Body, bodyB: *c.b3Body) bool {
    if (bodyA.type != c.b3_dynamicBody and bodyB.type != c.b3_dynamicBody) {
        return false;
    }

    var jointKey: c_int = undefined;
    var otherBodyId: c_int = undefined;
    if (bodyA.jointCount < bodyB.jointCount) {
        jointKey = bodyA.headJointKey;
        otherBodyId = bodyB.id;
    } else {
        jointKey = bodyB.headJointKey;
        otherBodyId = bodyA.id;
    }

    while (jointKey != c.B3_NULL_INDEX) {
        const jointId = jointKey >> 1;
        const edgeIndex = jointKey & 1;
        const otherEdgeIndex = edgeIndex ^ 1;

        const joint = array.get(&world.joints, jointId);
        if (joint.collideConnected == false and joint.edges[@intCast(otherEdgeIndex)].bodyId == otherBodyId) {
            return false;
        }

        jointKey = joint.edges[@intCast(edgeIndex)].nextKey;
    }

    return true;
}

// -- Coupling API --

pub export fn b3Body_GetSnapshots(bodyIds: [*c]const c.b3BodyId, count: c_int, snapshots: [*c]c.b3BodySnapshot) c_int {
    base.assert(bodyIds != null and snapshots != null);
    var i: usize = 0;
    while (i < count) : (i += 1) {
        const s = &snapshots[i];
        s.* = std.mem.zeroes(c.b3BodySnapshot);
        s.rotation = c.b3Quat_identity;

        const bodyId = bodyIds[i];
        if (c.b3Body_IsValid(bodyId) == false) {
            continue;
        }

        const world, const body = worldBody(bodyId);
        const sim = b3GetBodySim(world, body);

        s.origin = sim.transform.p;
        s.rotation = sim.transform.q;
        s.localCenter = sim.localCenter;
        s.linearVelocity = b3Body_GetLinearVelocity(bodyId);
        s.angularVelocity = b3Body_GetAngularVelocity(bodyId);
        s.invMass = b3Body_GetInverseMass(bodyId);
        s.localInertia = sim.inertia;
        s.localInvInertia = sim.invInertiaLocal;
        s.type = @bitCast(body.type);
        s.isValid = true;
        s.isAwake = (body.setIndex == c.b3_awakeSet);

        if (body.type != c.b3_dynamicBody) {
            // Box3D already stores zero inverse mass / inertia for static and kinematic bodies;
            // restate it so a consumer never sees a kinematic body as movable.
            s.invMass = 0.0;
            s.localInertia = c.b3Mat3_zero;
            s.localInvInertia = c.b3Mat3_zero;
        }
    }
    return count;
}

pub export fn b3Body_ApplyImpulses(bodyIds: [*c]const c.b3BodyId, count: c_int, linearImpulses: [*c]const c.b3Vec3, angularImpulses: [*c]const c.b3Vec3, wake: bool) void {
    base.assert(bodyIds != null);
    var i: usize = 0;
    while (i < count) : (i += 1) {
        const bodyId = bodyIds[i];
        if (c.b3Body_IsValid(bodyId) == false) {
            continue;
        }
        if (b3Body_GetType(bodyId) != c.b3_dynamicBody) {
            continue;
        }
        if (linearImpulses != null) {
            b3Body_ApplyLinearImpulseToCenter(bodyId, linearImpulses[i], wake);
        }
        if (angularImpulses != null) {
            b3Body_ApplyAngularImpulse(bodyId, angularImpulses[i], wake);
        }
    }
}

pub export fn b3Body_SetTargetTransforms(bodyIds: [*c]const c.b3BodyId, count: c_int, targets: [*c]const c.b3WorldTransform, timeStep: f32, wake: bool) c_int {
    base.assert(bodyIds != null and targets != null);

    var driven: c_int = 0;
    var i: usize = 0;
    while (i < count) : (i += 1) {
        const bodyId = bodyIds[i];
        if (c.b3Body_IsValid(bodyId) == false) {
            continue;
        }

        // A static body has no velocity to drive. b3Body_SetTargetTransform returns early
        // for it anyway; skipping here keeps the count honest.
        if (b3Body_GetType(bodyId) == c.b3_staticBody) {
            continue;
        }

        b3Body_SetTargetTransform(bodyId, targets[i], timeStep, wake);
        driven += 1;
    }

    return driven;
}

pub export fn b3Body_SetTransforms(bodyIds: [*c]const c.b3BodyId, count: c_int, positions: [*c]const c.b3Pos, rotations: [*c]const c.b3Quat) c_int {
    base.assert(bodyIds != null);

    var moved: c_int = 0;
    var i: usize = 0;
    while (i < count) : (i += 1) {
        const bodyId = bodyIds[i];
        if (c.b3Body_IsValid(bodyId) == false) {
            continue;
        }

        // A NULL array leaves that component alone, which means reading it back rather than
        // substituting an identity that would silently reset the body.
        const position = if (positions != null) positions[i] else b3Body_GetPosition(bodyId);
        const rotation = if (rotations != null) rotations[i] else b3Body_GetRotation(bodyId);

        b3Body_SetTransform(bodyId, position, rotation);
        moved += 1;
    }

    return moved;
}

pub export fn b3Body_SetVelocities(bodyIds: [*c]const c.b3BodyId, count: c_int, linearVelocities: [*c]const c.b3Vec3, angularVelocities: [*c]const c.b3Vec3) c_int {
    base.assert(bodyIds != null);

    var written: c_int = 0;
    var i: usize = 0;
    while (i < count) : (i += 1) {
        const bodyId = bodyIds[i];
        if (c.b3Body_IsValid(bodyId) == false) {
            continue;
        }

        if (b3Body_GetType(bodyId) == c.b3_staticBody) {
            continue;
        }

        if (linearVelocities != null) {
            b3Body_SetLinearVelocity(bodyId, linearVelocities[i]);
        }

        if (angularVelocities != null) {
            b3Body_SetAngularVelocity(bodyId, angularVelocities[i]);
        }

        written += 1;
    }

    return written;
}

pub export fn b3Body_GetMinExtent(bodyId: c.b3BodyId) f32 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).minExtent;
}

pub export fn b3Body_GetMaxExtent(bodyId: c.b3BodyId) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    return b3GetBodySim(world, body).maxExtent;
}

pub export fn b3Body_GetMaxExtentOrigin(bodyId: c.b3BodyId) c.b3Vec3 {
    const world, const body = worldBody(bodyId);
    const bodySim = b3GetBodySim(world, body);
    return c.b3Add(bodySim.maxExtent, c.b3Abs(bodySim.localCenter));
}
