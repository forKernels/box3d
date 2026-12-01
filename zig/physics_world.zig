//! Port of src/physics_world.c: the world registry, b3CreateWorld/b3DestroyWorld,
//! the step driver that runs each phase's tasks on the user task system, debug
//! draw, events, world queries and casts, explosions, and the debug validators.
//! Task order and per-worker partitioning are the C's: determinism is hashed
//! across worker counts.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

comptime {
    if (!(c.B3_MAX_WORLDS > 0)) @compileError("must be 1 or more");
    if (!(c.B3_MAX_WORLDS < std.math.maxInt(u16))) @compileError("B3_MAX_WORLDS limit exceeded");
}

const max_worlds: usize = c.B3_MAX_WORLDS;
const max_manifolds: usize = c.B3_MAX_MANIFOLDS;
const graph_color_count: usize = c.B3_GRAPH_COLOR_COUNT;
const body_type_count: usize = c.b3_bodyTypeCount;
const flt_max = std.math.floatMax(f32);
const flt_epsilon = std.math.floatEps(f32);

pub export var b3_worlds: [max_worlds]c.b3World = @splat(std.mem.zeroes(c.b3World));
pub export var b3_worldCount: c.b3AtomicInt = .{};
pub export var b3_maxWorldCount: c_int = 0;

// Contact, body sim and body flags as the u32 the flag fields hold.
const contactTouchingFlag: u32 = c.b3_contactTouchingFlag;
const contactEnableContactEvents: u32 = c.b3_contactEnableContactEvents;
const contactRecycleFlag: u32 = c.b3_contactRecycleFlag;
const simTouchingFlag: u32 = c.b3_simTouchingFlag;
const simDisjoint: u32 = c.b3_simDisjoint;
const simStartedTouching: u32 = c.b3_simStartedTouching;
const simStoppedTouching: u32 = c.b3_simStoppedTouching;
const simMeshContact: u32 = c.b3_simMeshContact;
const relativeTransformValid: u32 = c.b3_relativeTransformValid;
const simRecycled: u32 = c.b3_simRecycled;
const simRecycleHint: u32 = c.b3_simRecycleHint;
const isFastFlag: u32 = c.b3_isFast;
const isBulletFlag: u32 = c.b3_isBullet;
const isSpeedCappedFlag: u32 = c.b3_isSpeedCapped;
const hadTimeOfImpactFlag: u32 = c.b3_hadTimeOfImpact;
const dynamicFlag: u32 = c.b3_dynamicFlag;
const bodyTransientFlags: u32 = c.b3_bodyTransientFlags;

// constants.h's distances scale with b3GetLengthUnitsPerMeter(), a runtime call
// translate-c cannot fold, so they are functions here with the macros' float order.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}
fn speculativeDistance() f32 {
    return 4.0 * linearSlop();
}
fn meshRestOffset() f32 {
    return 1.0 * linearSlop();
}
fn contactRecycleDistance() f32 {
    return 10.0 * linearSlop();
}

// platform.h and ctz.h inline helpers that translate-c leaves as externs no object defines.
fn atomicStoreInt(a: *c.b3AtomicInt, value: c_int) void {
    @atomicStore(c_int, &a.value, value, .seq_cst);
}
fn atomicLoadInt(a: *c.b3AtomicInt) c_int {
    return @atomicLoad(c_int, &a.value, .seq_cst);
}
fn atomicFetchAddInt(a: *c.b3AtomicInt, increment: c_int) c_int {
    return @atomicRmw(c_int, &a.value, .Add, increment, .seq_cst);
}
fn ctz64(block: u64) u32 {
    return @ctz(block);
}
/// b3Prefetch: __builtin_prefetch( addr, 0, 3 )
fn prefetch(address: *const anyopaque) void {
    @prefetch(address, .{ .rw = .read, .locality = 3, .cache = .data });
}
/// Prefetch a byte range. The range may not be cache line aligned.
fn prefetchRange(address: *const anyopaque, byteCount: c_int) void {
    const p: [*]const u8 = @ptrCast(address);
    var offset: c_int = 0;
    while (offset < byteCount) : (offset += 64) {
        prefetch(p + usz(offset));
    }
    prefetch(p + usz(byteCount - 1));
}

/// shape.h's b3GetShapeMaterials. Its translation discards const and does not compile.
/// A single material shape presents its inline material as a one element array.
fn shapeMaterials(shape: *const c.b3Shape) [*c]c.b3SurfaceMaterial {
    return if (shape.materials != null) shape.materials else @constCast(&shape.material);
}

/// simd_sse2.h's b3OverlapV. The translation's b3AABBV holds __m128, which an extern struct
/// cannot. The SSE compare tests lanes x, y, z of lower <= other upper both ways, the same
/// six comparisons as simd_scalar.h, NaN included (an ordered compare fails either way).
fn overlapV(a: *const c.b3AABB, b: *const c.b3AABB) bool {
    return a.lowerBound.x <= b.upperBound.x and a.lowerBound.y <= b.upperBound.y and a.lowerBound.z <= b.upperBound.z and
        b.lowerBound.x <= a.upperBound.x and b.lowerBound.y <= a.upperBound.y and b.lowerBound.z <= a.upperBound.z;
}

/// A non-negative C int as an index.
fn usz(i: c_int) usize {
    return @intCast(i);
}

/// The int a tree proxy's user data carries: (int)userData.
fn userDataId(userData: u64) c_int {
    return @bitCast(@as(u32, @truncate(userData)));
}

/// A b3Array's live elements. Empty for count 0, whose data may be NULL, which Zig will not slice.
fn items(a: anytype) []std.meta.Child(@FieldType(@TypeOf(a.*), "data")) {
    if (a.count == 0) return &.{};
    return a.data[0..usz(a.count)];
}

/// B3_CHECK_INPUT / B3_CHECK_INPUT_RETURN: log and assert on bad input, then the caller returns.
fn checkInput(ok: bool, comptime condition: [:0]const u8, comptime src: std.builtin.SourceLocation) bool {
    if (ok == false) {
        c.b3Log("invalid input: %s in %s\n", condition.ptr, src.fn_name.ptr);
        base.assert(ok);
    }
    return ok;
}

/// B3_VALIDATE: an assert only when validation is compiled in.
fn validate(ok: bool) void {
    if (c.B3_ENABLE_VALIDATION != 0) base.assert(ok);
}

/// B3_REC: record a void op when a recording session is active.
fn rec(world: *c.b3World, comptime name: []const u8, args: @field(c, "b3RecArgs_" ++ name)) void {
    if (world.recording != null) {
        @field(c, "b3RecWrite_" ++ name)(world.recording, &args);
    }
}

fn hullMap(world: *c.b3World) *c.b3HullMap {
    return @ptrCast(@alignCast(world.hullDatabase));
}

pub export fn b3AddHullToDatabase(world: *c.b3World, src: *const c.b3HullData) *const c.b3HullData {
    const database = hullMap(world);

    // Compare by content to de-duplicate. Not trusting the hash.
    const itr = c.b3HullMap_get(database, src);
    if (c.b3HullMap_is_end(itr) == false) {
        // Bump reference count.
        itr.data.*.val += 1;
        return itr.data.*.key;
    }

    const clone = c.b3CloneHull(src);
    base.assert(clone != null);

    // Start with reference count of 1.
    _ = c.b3HullMap_insert(database, clone, 1);
    return clone;
}

pub export fn b3AddOwnedHullToDatabase(world: *c.b3World, owned: *c.b3HullData) *const c.b3HullData {
    const database = hullMap(world);

    const itr = c.b3HullMap_get(database, owned);
    if (c.b3HullMap_is_end(itr) == false) {
        itr.data.*.val += 1;
        c.b3DestroyHull(owned);
        return itr.data.*.key;
    }

    // Take ownership of input hull.
    _ = c.b3HullMap_insert(database, owned, 1);
    return owned;
}

pub export fn b3RemoveHullFromDatabase(world: *c.b3World, data: *const c.b3HullData) void {
    const database = hullMap(world);

    const itr = c.b3HullMap_get(database, data);
    base.assert(c.b3HullMap_is_end(itr) == false);

    itr.data.*.val -= 1;
    if (itr.data.*.val == 0) {
        // Erase through the iterator we already have so the lookup runs once.
        const owned: [*c]c.b3HullData = @constCast(itr.data.*.key);
        _ = c.b3HullMap_erase_itr(database, itr);
        c.b3DestroyHull(owned);
    }
}

pub export fn b3GetUnlockedWorldFromId(id: c.b3WorldId) ?*c.b3World {
    base.assert(1 <= id.index1 and id.index1 <= c.B3_MAX_WORLDS);
    const world = &b3_worlds[id.index1 - 1];
    base.assert(id.index1 == @as(c_int, world.worldId) + 1);
    base.assert(id.generation == world.generation);

    // A world accessed from an id should not be locked
    if (world.locked) {
        base.assert(false);
        return null;
    }
    return world;
}

pub export fn b3GetWorldFromId(id: c.b3WorldId) *c.b3World {
    base.assert(1 <= id.index1 and id.index1 <= c.B3_MAX_WORLDS);
    const world = &b3_worlds[id.index1 - 1];
    base.assert(id.index1 == @as(c_int, world.worldId) + 1);
    base.assert(id.generation == world.generation);
    return world;
}

pub export fn b3GetWorld(index: c_int) *c.b3World {
    base.assert(0 <= index and index < c.B3_MAX_WORLDS);
    const world = &b3_worlds[usz(index)];
    base.assert(world.worldId == index);
    return world;
}

pub export fn b3GetUnlockedWorld(index: c_int) ?*c.b3World {
    base.assert(0 <= index and index < c.B3_MAX_WORLDS);
    const world = &b3_worlds[usz(index)];
    base.assert(world.worldId == index);
    if (world.locked) {
        base.assert(false);
        return null;
    }

    return world;
}

fn defaultAddTaskFcn(task: ?*const c.b3TaskCallback, taskContext: ?*anyopaque, userContext: ?*anyopaque, taskType: c.b3TaskType) callconv(.c) ?*anyopaque {
    _ = userContext;
    _ = taskType;
    task.?(taskContext);
    return null;
}

fn defaultFinishTaskFcn(userTask: ?*anyopaque, userContext: ?*anyopaque) callconv(.c) void {
    _ = userTask;
    _ = userContext;
}

fn defaultFrictionCallback(frictionA: f32, materialA: u64, frictionB: f32, materialB: u64) callconv(.c) f32 {
    _ = materialA;
    _ = materialB;
    return @sqrt(frictionA * frictionB);
}

fn defaultRestitutionCallback(restitutionA: f32, materialA: u64, restitutionB: f32, materialB: u64) callconv(.c) f32 {
    _ = materialA;
    _ = materialB;
    return c.b3MaxFloat(restitutionA, restitutionB);
}

fn createWorkerContexts(world: *c.b3World) void {
    array.resize(&world.taskContexts, world.workerCount);
    array.memZero(&world.taskContexts);

    array.resize(&world.sensorTaskContexts, world.workerCount);
    array.memZero(&world.sensorTaskContexts);

    for (items(&world.taskContexts), items(&world.sensorTaskContexts)) |*taskContext, *sensorTaskContext| {
        taskContext.arena = c.b3CreateArena(128 * 1024);
        array.reserve(&taskContext.sensorHits, 8);
        array.reserve(&taskContext.pairKeys, 64);
        taskContext.contactStateBitSet = c.b3CreateBitSet(1024);
        taskContext.hitEventBitSet = c.b3CreateBitSet(1024);
        taskContext.hasHitEvents = false;
        taskContext.jointStateBitSet = c.b3CreateBitSet(1024);
        taskContext.awakeIslandBitSet = c.b3CreateBitSet(256);
        taskContext.splitIslandId = c.B3_NULL_INDEX;

        sensorTaskContext.eventBits = c.b3CreateBitSet(128);
    }
}

fn destroyWorkerContexts(world: *c.b3World) void {
    const workerCount = usz(world.workerCount);
    for (world.taskContexts.data[0..workerCount], world.sensorTaskContexts.data[0..workerCount]) |*taskContext, *sensorTaskContext| {
        c.b3DestroyArena(&taskContext.arena);
        array.destroy(&taskContext.sensorHits);
        array.destroy(&taskContext.pairKeys);
        c.b3DestroyBitSet(&taskContext.contactStateBitSet);
        c.b3DestroyBitSet(&taskContext.hitEventBitSet);
        c.b3DestroyBitSet(&taskContext.jointStateBitSet);
        c.b3DestroyBitSet(&taskContext.awakeIslandBitSet);

        c.b3DestroyBitSet(&sensorTaskContext.eventBits);
    }

    array.destroy(&world.taskContexts);
    array.destroy(&world.sensorTaskContexts);
}

pub export fn b3CreateWorld(def: *const c.b3WorldDef) c.b3WorldId {
    base.assert(def.internalValue == c.B3_SECRET_COOKIE);
    if (!checkInput(c.b3IsValidVec3(def.gravity), "b3IsValidVec3( def->gravity )", @src())) return .{};
    if (!checkInput(c.b3IsValidFloat(def.restitutionThreshold), "b3IsValidFloat( def->restitutionThreshold )", @src())) return .{};
    if (!checkInput(def.restitutionIterations >= 0, "def->restitutionIterations >= 0", @src())) return .{};
    if (!checkInput(c.b3IsValidFloat(def.hitEventThreshold), "b3IsValidFloat( def->hitEventThreshold )", @src())) return .{};
    if (!checkInput(c.b3IsValidFloat(def.contactHertz), "b3IsValidFloat( def->contactHertz )", @src())) return .{};
    if (!checkInput(c.b3IsValidFloat(def.contactDampingRatio), "b3IsValidFloat( def->contactDampingRatio )", @src())) return .{};
    if (!checkInput(c.b3IsValidFloat(def.contactSpeed), "b3IsValidFloat( def->contactSpeed )", @src())) return .{};
    if (!checkInput(c.b3IsValidFloat(def.maximumLinearSpeed) and def.maximumLinearSpeed > 0.0, "b3IsValidFloat( def->maximumLinearSpeed ) && def->maximumLinearSpeed > 0.0f", @src())) return .{};
    if (!checkInput(c.b3IsValidFloat(def.isotropicInertiaTolerance), "b3IsValidFloat( def->isotropicInertiaTolerance )", @src())) return .{};

    base.assert(linearSlop() <= meshRestOffset());
    base.assert(meshRestOffset() < speculativeDistance());

    var worldId: c_int = c.B3_NULL_INDEX;
    for (&b3_worlds, 0..) |*candidate, i| {
        if (candidate.inUse == false) {
            worldId = @intCast(i);
            break;
        }
    }

    if (worldId == c.B3_NULL_INDEX) {
        c.b3Log("B3_MAX_WORLDS of %d exceeded!!!", @as(c_int, c.B3_MAX_WORLDS));
        base.assert(worldId != c.B3_NULL_INDEX);
        return .{};
    }

    const oldCount = atomicFetchAddInt(&b3_worldCount, 1);
    b3_maxWorldCount = c.b3MaxInt(b3_maxWorldCount, oldCount + 1);

    c.b3InitializeContactRegisters();

    const world = &b3_worlds[usz(worldId)];
    const revision = world.generation;

    @memset(std.mem.asBytes(world), 0);

    world.simdWidth = c.b3GetSIMDWidth();

    world.worldId = @intCast(worldId);
    world.generation = revision;
    world.inUse = true;

    world.stack = c.b3CreateStack(2048);

    for (&world.manifoldAllocators, 0..) |*allocator, i| {
        allocator.* = c.b3CreateBlockAllocator((@as(c_int, @intCast(i)) + 1) * @as(c_int, @sizeOf(c.b3Manifold)), 0);
    }
    world.manifoldAllocatorMutex = c.b3CreateMutex();

    c.b3CreateBroadPhase(&world.broadPhase, &def.capacity);
    c.b3CreateGraph(&world.constraintGraph, 16);

    // pools
    world.bodyIdPool = c.b3CreateIdPool();

    const bodyCapacity = c.b3MaxInt(16, def.capacity.staticBodyCount + def.capacity.dynamicBodyCount);
    array.reserve(&world.bodies, bodyCapacity);
    array.reserve(&world.sleepingSets, 8);

    // add empty static, active, and disabled body sets
    world.solverSetIdPool = c.b3CreateIdPool();
    var set: c.b3SolverSet = std.mem.zeroes(c.b3SolverSet);

    // static set
    set.setIndex = c.b3AllocId(&world.solverSetIdPool);
    world.fixedSets[usz(set.setIndex)] = set;
    array.reserve(&c.b3GetSolverSet(world, c.b3_staticSet).*.bodySims, c.b3MaxInt(16, def.capacity.staticBodyCount));
    base.assert(c.b3GetSolverSet(world, c.b3_staticSet).*.setIndex == c.b3_staticSet);

    // disabled set
    set.setIndex = c.b3AllocId(&world.solverSetIdPool);
    world.fixedSets[usz(set.setIndex)] = set;
    base.assert(c.b3GetSolverSet(world, c.b3_disabledSet).*.setIndex == c.b3_disabledSet);

    // awake set
    set.setIndex = c.b3AllocId(&world.solverSetIdPool);
    world.fixedSets[usz(set.setIndex)] = set;
    array.reserve(&c.b3GetSolverSet(world, c.b3_awakeSet).*.bodySims, c.b3MaxInt(16, def.capacity.dynamicBodyCount));
    array.reserve(&c.b3GetSolverSet(world, c.b3_awakeSet).*.bodyStates, c.b3MaxInt(16, def.capacity.dynamicBodyCount));
    array.reserve(&c.b3GetSolverSet(world, c.b3_awakeSet).*.contactIndices, c.b3MaxInt(16, def.capacity.contactCount));
    base.assert(c.b3GetSolverSet(world, c.b3_awakeSet).*.setIndex == c.b3_awakeSet);

    world.shapeIdPool = c.b3CreateIdPool();

    const shapeCapacity = c.b3MaxInt(16, def.capacity.staticShapeCount + def.capacity.dynamicShapeCount);
    array.reserve(&world.shapes, shapeCapacity);
    array.reserve(&world.fatAABBs, shapeCapacity);

    world.hullDatabase = c.b3Alloc(@sizeOf(c.b3HullMap));
    c.b3HullMap_init(hullMap(world));

    world.names = c.b3CreateNameCache();

    world.contactIdPool = c.b3CreateIdPool();
    array.reserve(&world.contacts, c.b3MaxInt(16, def.capacity.contactCount));

    world.jointIdPool = c.b3CreateIdPool();
    array.reserve(&world.joints, 16);

    world.islandIdPool = c.b3CreateIdPool();
    array.reserve(&world.islands, c.b3MaxInt(16, def.capacity.dynamicBodyCount));

    array.reserve(&world.sensors, 4);

    array.reserve(&world.bodyMoveEvents, 4);
    array.reserve(&world.sensorBeginEvents, 4);
    array.reserve(&world.sensorEndEvents[0], 4);
    array.reserve(&world.sensorEndEvents[1], 4);
    array.reserve(&world.contactBeginEvents, 4);
    array.reserve(&world.contactEndEvents[0], 4);
    array.reserve(&world.contactEndEvents[1], 4);
    array.reserve(&world.contactHitEvents, 4);
    array.reserve(&world.jointEvents, 4);
    world.endEventArrayIndex = 0;

    world.stepIndex = 0;
    world.splitIslandId = c.B3_NULL_INDEX;
    world.gravity = def.gravity;
    world.hitEventThreshold = def.hitEventThreshold;
    world.restitutionThreshold = def.restitutionThreshold;
    world.restitutionIterations = c.b3ClampInt(def.restitutionIterations, 0, c.B3_MAX_RESTITUTION_ITERATIONS);
    world.enableRestitutionPropagation = def.enableRestitutionPropagation;
    world.maxLinearSpeed = def.maximumLinearSpeed;
    world.isotropicInertiaTolerance = c.b3ClampFloat(def.isotropicInertiaTolerance, 0.0, 1.0);
    world.contactSpeed = def.contactSpeed;
    world.contactHertz = def.contactHertz;
    world.contactDampingRatio = def.contactDampingRatio;
    world.contactRecycleDistance = contactRecycleDistance();

    world.frictionCallback = if (def.frictionCallback == null) &defaultFrictionCallback else def.frictionCallback;
    world.restitutionCallback = if (def.restitutionCallback == null) &defaultRestitutionCallback else def.restitutionCallback;

    world.enableSleep = def.enableSleep;
    world.locked = false;
    world.enableWarmStarting = true;
    world.enableContinuous = def.enableContinuous;
    world.enableSpeculative = true;
    world.useScheduler = false;
    world.userData = def.userData;

    // (int)def->workerCount, as the C's b3MinInt argument conversion
    const defWorkerCount: c_int = @bitCast(def.workerCount);
    if (def.workerCount > 0 and def.enqueueTask != null) {
        // External task system
        world.workerCount = c.b3MinInt(defWorkerCount, c.B3_MAX_WORKERS);
        world.enqueueTaskFcn = def.enqueueTask;
        world.finishTaskFcn = def.finishTask;
        world.userTaskContext = def.userTaskContext;
        world.scheduler = null;
    } else if (def.workerCount > 1) {
        // Built-in scheduler, created on the first b3World_Step
        world.workerCount = c.b3MinInt(defWorkerCount, c.B3_MAX_WORKERS);
        world.useScheduler = true;
        world.scheduler = null;
        world.enqueueTaskFcn = &c.b3SchedulerEnqueueTask;
        world.finishTaskFcn = &c.b3SchedulerFinishTask;
        world.userTaskContext = null;
    } else {
        // Serial fallback
        world.workerCount = 1;
        world.enqueueTaskFcn = &defaultAddTaskFcn;
        world.finishTaskFcn = &defaultFinishTaskFcn;
        world.userTaskContext = null;
        world.scheduler = null;
    }

    createWorkerContexts(world);

    world.stepContext = @ptrCast(@alignCast(c.b3AllocZero(@sizeOf(c.b3StepContext))));

    if (world.finishTaskFcn == null) {
        world.stepContext.*.batchSemaphore = c.b3CreateSemaphore(0);
        world.stepContext.*.treeSemaphore = c.b3CreateSemaphore(0);
    }

    world.debugBodySet = c.b3CreateBitSet(256);
    world.debugJointSet = c.b3CreateBitSet(256);
    world.debugContactSet = c.b3CreateBitSet(256);
    world.debugIslandSet = c.b3CreateBitSet(256);
    world.createDebugShape = def.createDebugShape;
    world.destroyDebugShape = def.destroyDebugShape;
    world.userDebugShapeContext = def.userDebugShapeContext;

    // add one to worldId so that 0 represents a null b3WorldId
    return .{ .index1 = @intCast(worldId + 1), .generation = world.generation };
}

pub export fn b3DestroyWorld(worldId: c.b3WorldId) void {
    _ = atomicFetchAddInt(&b3_worldCount, -1);

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    world.locked = true;

    // Detach any recording before teardown. The user owns and frees the recording buffer.
    c.b3StopRecordingInternal(world);

    if (world.scheduler != null) {
        c.b3DestroyScheduler(world.scheduler);
        world.scheduler = null;
    }

    if (world.stepContext.*.batchSemaphore != null) {
        c.b3DestroySemaphore(world.stepContext.*.batchSemaphore);
        c.b3DestroySemaphore(world.stepContext.*.treeSemaphore);
    }

    c.b3Free(world.stepContext, @sizeOf(c.b3StepContext));
    world.stepContext = null;

    c.b3DestroyBitSet(&world.debugBodySet);
    c.b3DestroyBitSet(&world.debugJointSet);
    c.b3DestroyBitSet(&world.debugContactSet);
    c.b3DestroyBitSet(&world.debugIslandSet);

    destroyWorkerContexts(world);

    array.destroy(&world.bodyMoveEvents);
    array.destroy(&world.sensorBeginEvents);
    array.destroy(&world.sensorEndEvents[0]);
    array.destroy(&world.sensorEndEvents[1]);
    array.destroy(&world.contactBeginEvents);
    array.destroy(&world.contactEndEvents[0]);
    array.destroy(&world.contactEndEvents[1]);
    array.destroy(&world.contactHitEvents);
    array.destroy(&world.jointEvents);

    for (items(&world.sensors)) |*sensor| {
        array.destroy(&sensor.hits);
        array.destroy(&sensor.overlaps1);
        array.destroy(&sensor.overlaps2);
    }

    array.destroy(&world.sensors);
    array.destroy(&world.bodies);

    for (items(&world.shapes)) |*shape| {
        if (shape.id != c.B3_NULL_INDEX) {
            c.b3DestroyShapeAllocations(world, shape);
        }
    }

    for (items(&world.contacts)) |*contact| {
        if (contact.contactId != c.B3_NULL_INDEX) {
            if (contact.flags & simMeshContact != 0) {
                array.destroy(&contact.unnamed_0.meshContact.triangleCache);
            }
        }
    }

    // Destroying every shape above released all hull references, so the database is empty.
    base.assert(c.b3HullMap_size(hullMap(world)) == 0);
    c.b3HullMap_cleanup(hullMap(world));
    c.b3Free(world.hullDatabase, @sizeOf(c.b3HullMap));
    world.hullDatabase = null;

    c.b3DestroyNameCache(&world.names);

    array.destroy(&world.shapes);
    array.destroy(&world.fatAABBs);
    array.destroy(&world.contacts);
    array.destroy(&world.joints);

    for (items(&world.islands)) |*island| {
        array.destroy(&island.bodies);
        array.destroy(&island.contacts);
        array.destroy(&island.joints);
    }
    array.destroy(&world.islands);

    // Destroy solver sets
    const setCapacity = c.b3GetSolverSetCount(world);
    var i: c_int = 0;
    while (i < setCapacity) : (i += 1) {
        const set = c.b3GetSolverSet(world, i);
        if (set.*.setIndex != c.B3_NULL_INDEX) {
            c.b3DestroySolverSet(world, i);
        }
    }

    array.destroy(&world.sleepingSets);

    c.b3DestroyGraph(&world.constraintGraph);
    c.b3DestroyBroadPhase(&world.broadPhase);

    c.b3DestroyIdPool(&world.bodyIdPool);
    c.b3DestroyIdPool(&world.shapeIdPool);
    c.b3DestroyIdPool(&world.contactIdPool);
    c.b3DestroyIdPool(&world.jointIdPool);
    c.b3DestroyIdPool(&world.islandIdPool);
    c.b3DestroyIdPool(&world.solverSetIdPool);

    for (&world.manifoldAllocators) |*allocator| {
        c.b3DestroyBlockAllocator(allocator);
    }
    c.b3DestroyMutex(world.manifoldAllocatorMutex);

    c.b3DestroyStack(&world.stack);

    // Wipe world but preserve generation
    const generation = world.generation;
    @memset(std.mem.asBytes(world), 0);
    world.generation = generation + 1;
}

pub export fn b3GetWorldCount() c_int {
    return atomicLoadInt(&b3_worldCount);
}

pub export fn b3GetMaxWorldCount() c_int {
    return b3_maxWorldCount;
}

// Issues T0 prefetches across the cache lines of a b3Contact (216 B / 4 lines).
// Used to hide the random-access latency of contact lookups while we work on an
// earlier index.
// Stage 1: the contact
fn prefetchContactHeader(contact: *const c.b3Contact) void {
    prefetchRange(contact, @sizeOf(c.b3Contact));
}

// Stage 2: requires the contact header. Prefetch the body sims, the fat AABBs, and the single manifold.
fn prefetchContactData(contact: *const c.b3Contact, awakeSims: [*c]const c.b3BodySim, staticSims: [*c]const c.b3BodySim, fatAABBs: [*c]const c.b3AABB) void {
    // Contacts that are not recycled read and write the manifold in the narrow phase
    if (contact.manifoldCount == 1 and (contact.flags & simRecycleHint) == 0) {
        prefetchRange(contact.manifolds, @sizeOf(c.b3Manifold));
    }

    const encodedA = contact.encodedBodySimA;
    const encodedB = contact.encodedBodySimB;

    if (encodedA >= 0) {
        prefetch(awakeSims + usz(encodedA));
    } else if (c.b3IsStaticSimIndex(encodedA)) {
        prefetch(staticSims + usz(-encodedA - 2));
    }

    if (encodedB >= 0) {
        prefetch(awakeSims + usz(encodedB));
    } else if (c.b3IsStaticSimIndex(encodedB)) {
        prefetch(staticSims + usz(-encodedB - 2));
    }

    prefetch(fatAABBs + usz(contact.shapeIdA));
    prefetch(fatAABBs + usz(contact.shapeIdB));
}

fn resolveContactBodySim(world: *c.b3World, awakeSims: [*c]c.b3BodySim, staticSims: [*c]c.b3BodySim, encodedIndex: c_int, bodyId: c_int) *c.b3BodySim {
    if (encodedIndex >= 0) {
        return awakeSims + usz(encodedIndex);
    }

    if (c.b3IsStaticSimIndex(encodedIndex)) {
        return staticSims + usz(-encodedIndex - 2);
    }

    const body = array.get(&world.bodies, bodyId);
    const set = c.b3GetSolverSet(world, body.setIndex);
    return array.get(&set.*.bodySims, body.localIndex);
}

fn collideTask(startIndex: c_int, endIndex: c_int, workerIndex: c_int, context: ?*anyopaque) callconv(.c) void {
    const stepContext: *c.b3StepContext = @ptrCast(@alignCast(context));
    const world: *c.b3World = stepContext.world;
    const graph = &world.constraintGraph;
    const taskContext: *c.b3TaskContext = world.taskContexts.data + usz(workerIndex);
    const contactIndices = stepContext.awakeContactIndices;
    const contacts = world.contacts.data;
    const shapes = world.shapes.data;
    const fatAABBs = world.fatAABBs.data;
    const awakeSims = c.b3GetSolverSet(world, c.b3_awakeSet).*.bodySims.data;
    const staticSims = c.b3GetSolverSet(world, c.b3_staticSet).*.bodySims.data;

    base.assert(startIndex < endIndex);

    const recycleDistance = world.contactRecycleDistance;
    const speculative = speculativeDistance();
    const recycleDistanceNonTouching = c.b3MinFloat(recycleDistance, speculative);

    // Touching contacts are in the constraint graph and the contact solver prepare stage
    // updates recycled manifolds. This only works if the solver runs.
    const deferRecycledUpdate = stepContext.solveSkipped == false;

    // Two stage prefetch. The header is prefetched first so the second stage can read
    // the manifold count, body sim indices, and shape ids.
    const headerPrefetchDistance = 8;
    const dataPrefetchDistance = 4;

    var i = startIndex;
    while (i < endIndex) : (i += 1) {
        if (i + headerPrefetchDistance < endIndex) {
            prefetchContactHeader(contacts + usz(contactIndices[usz(i + headerPrefetchDistance)]));
        }

        if (i + dataPrefetchDistance < endIndex) {
            prefetchContactData(contacts + usz(contactIndices[usz(i + dataPrefetchDistance)]), awakeSims, staticSims, fatAABBs);
        }

        const contactIndex = contactIndices[usz(i)];
        base.assert(contactIndex < world.contacts.count);

        const contact: *c.b3Contact = contacts + usz(contactIndex);
        validate(contact.contactId == contactIndex);

        const shapeIdA = contact.shapeIdA;
        const shapeIdB = contact.shapeIdB;

        // Do proxies still overlap?
        const overlap = overlapV(fatAABBs + usz(shapeIdA), fatAABBs + usz(shapeIdB));
        if (overlap == false) {
            // This contact will be destroyed
            contact.flags |= simDisjoint;
            contact.flags &= ~simTouchingFlag;
            c.b3SetBit(&taskContext.contactStateBitSet, @intCast(contactIndex));
            continue;
        }

        const shapeA: *c.b3Shape = shapes + usz(shapeIdA);
        const shapeB: *c.b3Shape = shapes + usz(shapeIdB);

        // Update contact respecting shape/body order (A,B)
        const encodedA = contact.encodedBodySimA;
        const encodedB = contact.encodedBodySimB;
        const bodySimA = resolveContactBodySim(world, awakeSims, staticSims, encodedA, contact.edges[0].bodyId);
        const bodySimB = resolveContactBodySim(world, awakeSims, staticSims, encodedB, contact.edges[1].bodyId);

        const wasTouching = (contact.flags & simTouchingFlag) != 0;

        const transformA = bodySimA.transform;
        const transformB = bodySimB.transform;

        // This is really just needed for mesh collision to prevent tunneling.
        const isFast = ((bodySimA.flags | bodySimB.flags) & isFastFlag) != 0;

        const recycleTolerance = if (wasTouching) recycleDistance else recycleDistanceNonTouching;

        // Contact recycling optimization. Please cite this library if you use this optimization.
        // This is inspired by persistent contact manifolds used in some physics engines, such as PhysX.
        // However, this allows larger relative motion and has fewer tuning parameters (just one).
        if (isFast == false and recycleDistance > 0.0 and (contact.flags & relativeTransformValid) != 0 and
            (contact.flags & contactRecycleFlag) != 0)
        {
            // The scalar part of b3InvMulQuat is just the quaternion dot product.
            // cos(relative_angle/2) = scalar(conj(q1) * q2) = dot(q1, q2)
            // A small relative angle means this value is close to 1. Need to use abs or square
            // due to double cover.
            const angleA = c.b3DotQuat(transformA.q, contact.cachedRotationA);
            const angleB = c.b3DotQuat(transformB.q, contact.cachedRotationB);
            const angularDistance = c.b3MinFloat(angleA * angleA, angleB * angleB);

            const xf = c.b3InvMulWorldTransforms(transformA, transformB);
            const xfc = contact.cachedRelativePose;
            const maxExtentA = if (c.b3IsStaticSimIndex(encodedA)) c.b3Vec3_zero else bodySimA.maxExtent;
            const maxExtentB = if (c.b3IsStaticSimIndex(encodedB)) c.b3Vec3_zero else bodySimB.maxExtent;
            const maxExtent = c.b3Max(maxExtentA, maxExtentB);

            // Variation of Conservative Advancement
            // distance + 2 * length(modified_cross(|qr.v|, maxExtent)) < recycleTolerance.
            // 2*|qr.v| == 2*|sin(theta/2)| ~= theta for small angles.
            const distSquared = c.b3DistanceSquared(xf.p, xfc.p);

            if (angularDistance > c.B3_CONTACT_RECYCLE_ANGULAR_DISTANCE and distSquared < recycleTolerance * recycleTolerance) {
                const distance = @sqrt(distSquared);
                const slack = recycleTolerance - distance;

                // qr = inv( inv(qA0) * qB0 ) * inv(qA) * qB
                //    = inv(qB0) * qA0 * inv(qA) * qB
                // Suppose A is static
                // qr = inv(qB0) * qA0 * inv(qA0) * qB
                //    = inv(qB0) * qB
                // qB = qB0 * qr
                // Therefore qr is associated with the local angular velocity of body B when A is static.
                const qr = c.b3InvMulQuat(xfc.q, xf.q);
                const arc = c.b3ModifiedCross(c.b3Abs(qr.v), maxExtent);

                const arcSq = 4.0 * c.b3LengthSquared(arc);
                if (arcSq < slack * slack) {
                    contact.flags |= simRecycleHint;

                    const manifoldCount = contact.manifoldCount;
                    if (manifoldCount > 0) {
                        if (deferRecycledUpdate) {
                            // The contact solver updates the separation while it loads the manifolds.
                            // This avoids touching the manifolds in the narrow phase.
                            contact.flags |= simRecycled;
                        } else {
                            c.b3UpdateRecycledManifolds(contact, bodySimA, bodySimB);
                        }
                    }

                    // Diagnostics
                    taskContext.recycledContactCount += 1;
                    const bucketIndex = c.b3MinInt(manifoldCount, c.B3_MAX_MANIFOLDS);
                    if (bucketIndex > 0) {
                        taskContext.manifoldCounts[usz(bucketIndex - 1)] += 1;
                    }

                    // Contact is recycled. This also skips updating other aspects of the contact
                    // such as material parameters.
                    continue;
                }
            }
        }

        // Caching for contact recycling.
        contact.flags &= ~(simRecycled | simRecycleHint);
        contact.cachedRotationA = transformA.q;
        contact.cachedRotationB = transformB.q;
        contact.cachedRelativePose = c.b3InvMulWorldTransforms(transformA, transformB);
        contact.flags |= relativeTransformValid;

        // This updates solid contacts
        const touching = c.b3UpdateContact(world, workerIndex, contact, shapeA, bodySimA.localCenter, &bodySimA.transform, shapeB, bodySimB.localCenter, &bodySimB.transform, isFast, &taskContext.arena);

        const bucketIndex = c.b3MinInt(contact.manifoldCount, c.B3_MAX_MANIFOLDS);
        if (bucketIndex > 0) {
            taskContext.manifoldCounts[usz(bucketIndex - 1)] += 1;
        }

        // Update the mesh contact spec
        if (touching == true and wasTouching == true and (contact.flags & simMeshContact) != 0) {
            base.assert(contact.colorIndex != c.B3_NULL_INDEX);
            base.assert(0 <= contact.colorIndex and contact.colorIndex < c.B3_GRAPH_COLOR_COUNT);
            const color = &graph.colors[usz(contact.colorIndex)];
            const spec = array.get(&color.contacts, contact.localIndex);
            spec.manifoldCount = @intCast(contact.manifoldCount);
        }

        // State changes that affect island connectivity. Also affects contact events.
        if (touching == true and wasTouching == false) {
            contact.flags |= simStartedTouching;
            c.b3SetBit(&taskContext.contactStateBitSet, @intCast(contactIndex));
        } else if (touching == false and wasTouching == true) {
            contact.flags |= simStoppedTouching;
            c.b3SetBit(&taskContext.contactStateBitSet, @intCast(contactIndex));
        }

        if (touching) {
            const manifolds = contact.manifolds;
            for (manifolds[0..usz(contact.manifoldCount)]) |*manifold| {
                for (manifold.points[0..usz(manifold.pointCount)]) |*mp| {
                    // Cache separation
                    mp.baseSeparation = mp.separation;
                }
            }
        }
    }
}

fn addNonTouchingContact(world: *c.b3World, contact: *c.b3Contact) void {
    base.assert(contact.setIndex == c.b3_awakeSet);
    const set = c.b3GetSolverSet(world, c.b3_awakeSet);
    contact.colorIndex = c.B3_NULL_INDEX;
    contact.localIndex = set.*.contactIndices.count;
    array.push(&set.*.contactIndices, contact.contactId);
}

fn removeNonTouchingContact(world: *c.b3World, setIndex: c_int, localIndex: c_int) void {
    const set = c.b3GetSolverSet(world, setIndex);
    const movedIndex = array.removeSwap(&set.*.contactIndices, localIndex);
    if (movedIndex != c.B3_NULL_INDEX) {
        const movedContactIndex = set.*.contactIndices.data[usz(localIndex)];
        const movedContact = array.get(&world.contacts, movedContactIndex);
        base.assert(movedContact.setIndex == setIndex);
        base.assert(movedContact.colorIndex == c.B3_NULL_INDEX);
        base.assert(movedContact.localIndex == movedIndex);
        movedContact.localIndex = localIndex;
    }
}

/// Narrow-phase collision
fn beginCollide(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;

    base.assert(world.workerCount > 0);

    // Gather contacts from all the graph colors into a single array for easier parallel-for
    var touchingCount: c_int = 0;

    const graphColors = &world.constraintGraph.colors;
    for (graphColors) |*color| {
        touchingCount += color.convexContacts.count + color.contacts.count;
    }

    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    const nonTouchingCount = awakeSet.*.contactIndices.count;

    const contactCount = touchingCount + nonTouchingCount;
    context.collideContactCount = contactCount;

    if (contactCount == 0) return;

    const contactIndices: [*c]c_int = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, contactCount * @as(c_int, @sizeOf(c_int)), "contact indices")));

    var contactIndex: usize = 0;
    for (graphColors) |*color| {
        for (items(&color.convexContacts)) |id| {
            contactIndices[contactIndex] = id;
            contactIndex += 1;
        }

        for (items(&color.contacts)) |spec| {
            contactIndices[contactIndex] = spec.contactId;
            contactIndex += 1;
        }
    }

    base.assert(contactIndex == touchingCount);

    if (nonTouchingCount > 0) {
        const nonTouchingIndices = awakeSet.*.contactIndices.data;
        @memcpy(contactIndices[usz(touchingCount)..usz(contactCount)], nonTouchingIndices[0..usz(nonTouchingCount)]);
    }

    context.awakeContactIndices = contactIndices;

    // Contact bit set on ids because contact pointers are unstable as they move between touching and not touching.
    const contactIdCapacity = c.b3GetIdCapacity(&world.contactIdPool);
    for (world.taskContexts.data[0..usz(world.workerCount)]) |*taskContext| {
        c.b3SetBitCountAndClear(&taskContext.contactStateBitSet, @intCast(contactIdCapacity));
        taskContext.satCallCount = 0;
        taskContext.satCacheHitCount = 0;
        taskContext.recycledContactCount = 0;
        @memset(&taskContext.manifoldCounts, 0);
    }

    // Task should take at least 40us on a 4GHz CPU (10K cycles)
    const minRange = 20;
    c.b3StageParallelFor(world, c.b3_taskCollide, &collideTask, contactCount, minRange, context);
}

fn endCollide(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;

    if (context.collideContactCount == 0) return;

    c.b3StackFree(&world.stack, context.awakeContactIndices);
    context.awakeContactIndices = null;

    // Serially update contact state
    // todo bring this zone together with island merge
    const satMultiplier: c_int = if (context.dt > 0.0) 1 else 0;

    // Bitwise OR all contact bits
    const taskContexts = world.taskContexts.data[0..usz(world.workerCount)];
    const bitSet = &taskContexts[0].contactStateBitSet;
    world.satCallCount = satMultiplier * taskContexts[0].satCallCount;
    world.satCacheHitCount = satMultiplier * taskContexts[0].satCacheHitCount;
    world.manifoldCounts = taskContexts[0].manifoldCounts;

    for (taskContexts[1..]) |*taskContext| {
        c.b3InPlaceUnion(bitSet, &taskContext.contactStateBitSet);
        world.satCallCount += taskContext.satCallCount;
        world.satCacheHitCount += taskContext.satCacheHitCount;
        for (&world.manifoldCounts, taskContext.manifoldCounts) |*count, workerCount| {
            count.* += workerCount;
        }
    }

    // Release per-step overflow blocks and grow the backing capacity if last
    // step's demand exceeded it. Contact processing is the only consumer of
    // these arenas and is finished by this point.
    for (taskContexts) |*taskContext| {
        c.b3ArenaSync(&taskContext.arena);
    }

    const endEventArrayIndex = world.endEventArrayIndex;

    const shapes = world.shapes.data;
    const worldId = world.worldId;

    // Process contact state changes. Iterate over set bits
    var k: u32 = 0;
    while (k < bitSet.blockCount) : (k += 1) {
        var bits = bitSet.bits[k];
        while (bits != 0) {
            const ctz = ctz64(bits);
            const contactId: c_int = @intCast(64 * k + ctz);

            const contact = array.get(&world.contacts, contactId);
            base.assert(contact.setIndex == c.b3_awakeSet);

            const shapeA = &shapes[usz(contact.shapeIdA)];
            const shapeB = &shapes[usz(contact.shapeIdB)];
            const shapeIdA: c.b3ShapeId = .{ .index1 = shapeA.id + 1, .world0 = worldId, .generation = shapeA.generation };
            const shapeIdB: c.b3ShapeId = .{ .index1 = shapeB.id + 1, .world0 = worldId, .generation = shapeB.generation };
            const contactFullId: c.b3ContactId = .{
                .index1 = contactId + 1,
                .world0 = worldId,
                .padding = 0,
                .generation = contact.generation,
            };
            const flags = contact.flags;

            if (flags & simDisjoint != 0) {
                // Bounding boxes no longer overlap
                c.b3DestroyContact(world, contact, false);
            } else if (flags & simStartedTouching != 0) {
                base.assert(contact.islandId == c.B3_NULL_INDEX);

                if (flags & contactEnableContactEvents != 0) {
                    array.push(&world.contactBeginEvents, .{ .shapeIdA = shapeIdA, .shapeIdB = shapeIdB, .contactId = contactFullId });
                }

                base.assert(contact.manifoldCount > 0);
                base.assert(contact.setIndex == c.b3_awakeSet);

                // Link first because this wakes colliding bodies and ensures the body sims
                // are in the correct place.
                contact.flags &= ~simStartedTouching;
                contact.flags |= contactTouchingFlag;
                c.b3LinkContact(world, contact);

                // Make sure these didn't change
                base.assert(contact.colorIndex == c.B3_NULL_INDEX);

                // Contact sim pointer may have become orphaned due to awake set growth,
                // so I just need to refresh it.

                const oldLocalIndex = contact.localIndex;

                c.b3AddContactToGraph(world, contact);
                removeNonTouchingContact(world, c.b3_awakeSet, oldLocalIndex);
            } else if (flags & simStoppedTouching != 0) {
                contact.flags &= ~simStoppedTouching;
                contact.flags &= ~contactTouchingFlag;

                if (contact.flags & contactEnableContactEvents != 0) {
                    array.push(&world.contactEndEvents[usz(endEventArrayIndex)], .{ .shapeIdA = shapeIdA, .shapeIdB = shapeIdB, .contactId = contactFullId });
                }

                base.assert(contact.manifoldCount == 0);

                // Cache these here for the remove below
                const colorIndex = contact.colorIndex;
                const localIndex = contact.localIndex;

                c.b3UnlinkContact(world, contact);
                const bodyIdA = contact.edges[0].bodyId;
                const bodyIdB = contact.edges[1].bodyId;

                addNonTouchingContact(world, contact);

                const isMeshContact = (contact.flags & simMeshContact) != 0;
                c.b3RemoveContactFromGraph(world, bodyIdA, bodyIdB, colorIndex, localIndex, isMeshContact);
            }

            // Clear the smallest set bit
            bits = bits & (bits - 1);
        }
    }

    b3ValidateSolverSets(world);
    b3ValidateContacts(world);
}

fn prepareStepContext(world: *c.b3World, context: *c.b3StepContext) void {
    const timeStep = context.dt;
    context.subStepCount = c.b3MaxInt(1, context.subStepCount);

    if (timeStep > 0.0) {
        context.inv_dt = 1.0 / timeStep;
        context.h = timeStep / @as(f32, @floatFromInt(context.subStepCount));
        context.inv_h = @as(f32, @floatFromInt(context.subStepCount)) * context.inv_dt;
    } else {
        context.inv_dt = 0.0;
        context.h = 0.0;
        context.inv_h = 0.0;
    }

    world.inv_h = context.inv_h;
    world.inv_dt = context.inv_dt;

    // Hertz values get reduced for large time steps
    const contactHertz = c.b3MinFloat(world.contactHertz, 0.125 * context.inv_h);
    context.contactSoftness = c.b3MakeSoft(contactHertz, world.contactDampingRatio, context.h);
    context.staticSoftness = c.b3MakeSoft(2.0 * contactHertz, 0.5 * world.contactDampingRatio, context.h);

    context.maxLinearVelocity = world.maxLinearSpeed;
    context.enableWarmStarting = world.enableWarmStarting;
}

fn makeTaskBatch(context: *c.b3StepContext) c.b3TaskBatch {
    const deferredCount: c_int = if (context.batchTaskBase == 0 and context.tasks[0].deferred) 1 else 0;
    atomicStoreInt(&context.pendingCount, context.batchTaskCount - deferredCount);

    const tasks: [*]c.b3Task = &context.tasks;
    return .{
        .tasks = tasks + usz(context.batchTaskBase),
        .count = context.batchTaskCount,
        .joinTasks = if (context.joinTree) tasks else null,
        .joinCount = if (context.joinTree) 1 else 0,
    };
}

fn launchTreeTask(context: *c.b3StepContext, deferred: bool) void {
    base.assert(context.treeStaged and context.treeLaunched == false);
    context.batchTaskBase = 0;
    context.batchTaskCount += 1;
    context.treeLaunched = true;

    if (deferred == false) {
        context.tasks[0].deferred = false;
        atomicStoreInt(&context.treePending, 0);
    }
}

fn joinTreeTask(context: *c.b3StepContext) void {
    if (context.treeStaged) {
        base.assert(atomicLoadInt(&context.treePending) == 0);
        context.treeStaged = false;
        c.b3ValidateNoMoved(&context.world.*.broadPhase);
    }
}

fn enterSensors(world: *c.b3World, context: *c.b3StepContext) void {
    context.phase = c.b3_stepSensors;
    context.sensorTicks = c.b3GetTicks();
    c.b3BeginSensors(world);
}

fn endStep(world: *c.b3World) void {
    const context: *c.b3StepContext = world.stepContext;
    base.assert(context.treeStaged == false);

    world.profile.step = c.b3GetMilliseconds(context.stepTicks);

    base.assert(world.stack.allocation == 0);

    // Ensure stack is large enough
    c.b3GrowStack(&world.stack);

    // Swap end event array buffers
    world.endEventArrayIndex = 1 - world.endEventArrayIndex;
    array.clear(&world.sensorEndEvents[usz(world.endEventArrayIndex)]);
    array.clear(&world.contactEndEvents[usz(world.endEventArrayIndex)]);

    if (world.recording != null) {
        const worldId: c.b3WorldId = .{ .index1 = world.worldId + 1, .generation = world.generation };
        const hash = c.b3HashWorldState(world);
        const stateHash: c.b3RecArgs_StateHash = .{ .world = worldId, .hash = hash };
        c.b3RecWrite_StateHash(world.recording, &stateHash);

        // Fold this step's world bounds into the recording so a viewer can frame the whole motion.
        var worldBounds: c.b3AABB = std.mem.zeroes(c.b3AABB);
        var haveBounds = false;
        for (&world.broadPhase.trees) |*tree| {
            if (c.b3DynamicTree_GetProxyCount(tree) == 0) {
                continue;
            }
            const bounds = c.b3DynamicTree_GetRootBounds(tree);
            worldBounds = if (haveBounds) c.b3AABB_Union(worldBounds, bounds) else bounds;
            haveBounds = true;
        }
        if (haveBounds) {
            c.b3RecAccumulateBounds(world.recording, worldBounds);
        }
    }

    context.phase = c.b3_stepIdle;
    world.locked = false;
}

/// Runs the step's phases in order until one stages tasks, and returns that batch.
/// Returns an empty batch once the step is complete.
fn advanceStep(world: *c.b3World) c.b3TaskBatch {
    const context: *c.b3StepContext = world.stepContext;

    while (true) {
        c.b3ResetTaskBatch(context);

        switch (context.phase) {
            c.b3_stepBegin => {
                context.phase = c.b3_stepCrossPairs;
                context.pairTicks = c.b3GetTicks();
                context.pairsUpdated = c.b3BeginPairs(world);
            },

            c.b3_stepCrossPairs => {
                context.phase = c.b3_stepSelfPairs;
                if (context.pairsUpdated) {
                    c.b3StageSelfPairs(world);
                }
            },

            c.b3_stepSelfPairs => {
                if (context.pairsUpdated) {
                    c.b3EndPairs(world);
                }
                world.profile.pairs = c.b3GetMilliseconds(context.pairTicks);

                prepareStepContext(world, context);

                context.phase = c.b3_stepCollide;
                context.collideTicks = c.b3GetTicks();
                context.solveSkipped =
                    (context.dt > 0.0) == false or c.b3GetSolverSet(world, c.b3_awakeSet).*.bodySims.count == 0;

                beginCollide(context);

                if (context.treeStaged and (context.batchTaskCount > 0 or context.solveSkipped)) {
                    launchTreeTask(context, context.solveSkipped == false);
                }
            },

            c.b3_stepCollide => collide: {
                endCollide(context);
                world.profile.collide = c.b3GetMilliseconds(context.collideTicks);

                // Integrate velocities, solve velocity constraints, and integrate positions.
                if (context.dt > 0.0) {
                    context.phase = c.b3_stepSolve;
                    context.solveTicks = c.b3GetTicks();
                    if (c.b3BeginSolve(world, context)) {
                        base.assert(context.solveSkipped == false);
                        if (context.treeStaged) {
                            if (context.treeLaunched) {
                                context.joinTree = true;
                            } else {
                                launchTreeTask(context, false);
                            }
                        }
                        break :collide;
                    }

                    world.profile.solve = c.b3GetMilliseconds(context.solveTicks);
                }

                base.assert(context.solveSkipped);
                joinTreeTask(context);
                enterSensors(world, context);
            },

            c.b3_stepSolve => {
                joinTreeTask(context);
                context.phase = c.b3_stepFinalize;
                c.b3BeginFinalize(world, context);
            },

            c.b3_stepFinalize => {
                context.phase = c.b3_stepBullets;
                c.b3BeginBullets(world, context);
            },

            c.b3_stepBullets => {
                c.b3EndBullets(world, context);
                world.profile.solve = c.b3GetMilliseconds(context.solveTicks);
                enterSensors(world, context);
            },

            c.b3_stepSensors => {
                c.b3EndSensors(world);
                world.profile.sensors = c.b3GetMilliseconds(context.sensorTicks);
                endStep(world);
                return .{};
            },

            else => {
                base.assert(false);
                return .{};
            },
        }

        if (context.batchTaskCount > 0) {
            return makeTaskBatch(context);
        }
    }
}

fn startStep(world: *c.b3World, worldId: c.b3WorldId, timeStep: f32, subStepCount: c_int, signalSemaphores: bool) c.b3TaskBatch {
    // Record step inputs before simulation runs
    rec(world, "Step", .{ .world = worldId, .dt = timeStep, .subStepCount = subStepCount });

    // Clear debug buffers
    for (world.taskContexts.data[0..usz(world.workerCount)]) |*taskContext| {
        taskContext.pointCount = 0;
        taskContext.lineCount = 0;
    }

    // Prepare to capture events
    // Ensure user does not access stale data if there is an early return
    array.clear(&world.bodyMoveEvents);
    array.clear(&world.sensorBeginEvents);
    array.clear(&world.contactBeginEvents);
    array.clear(&world.contactHitEvents);
    array.clear(&world.jointEvents);

    world.profile = std.mem.zeroes(c.b3Profile);

    world.locked = true;

    const context: *c.b3StepContext = world.stepContext;
    const batchSemaphore = context.batchSemaphore;
    const treeSemaphore = context.treeSemaphore;
    @memset(std.mem.asBytes(context), 0);
    context.batchSemaphore = batchSemaphore;
    context.treeSemaphore = treeSemaphore;
    context.signalSemaphores = signalSemaphores;
    base.assert(signalSemaphores == false or (batchSemaphore != null and treeSemaphore != null));

    context.world = world;
    context.dt = timeStep;
    context.subStepCount = subStepCount;
    context.phase = c.b3_stepBegin;
    context.stepTicks = c.b3GetTicks();

    {
        const capacity = &world.maxCapacity;
        capacity.staticShapeCount = c.b3MaxInt(capacity.staticShapeCount, world.broadPhase.trees[c.b3_staticBody].proxyCount);
        capacity.dynamicShapeCount = c.b3MaxInt(capacity.dynamicShapeCount, world.broadPhase.trees[c.b3_dynamicBody].proxyCount);

        const staticBodyCount = c.b3GetSolverSet(world, c.b3_staticSet).*.bodySims.count;
        capacity.staticBodyCount = c.b3MaxInt(capacity.staticBodyCount, staticBodyCount);

        // this includes kinematic bodies
        const totalBodyCount = c.b3GetIdCount(&world.bodyIdPool);
        capacity.dynamicBodyCount = c.b3MaxInt(capacity.dynamicBodyCount, totalBodyCount - staticBodyCount);

        const totalContactCount = c.b3GetIdCount(&world.contactIdPool);
        capacity.contactCount = c.b3MaxInt(capacity.contactCount, totalContactCount);
    }

    return advanceStep(world);
}

fn continueStepInternal(world: *c.b3World) c.b3TaskBatch {
    const context: *c.b3StepContext = world.stepContext;
    base.assert(atomicLoadInt(&context.pendingCount) == 0);
    base.assert(context.joinTree == false or atomicLoadInt(&context.treePending) == 0);
    return advanceStep(world);
}

const StepDriver = struct {
    world: *c.b3World,
    treeTask: ?*anyopaque,
    enqueueCount: c_int,
    useFinish: bool,
};

/// Enqueues all but the last task of a batch, runs the last one on this thread, then waits.
fn runTaskBatch(driver: *StepDriver, batch: c.b3TaskBatch) void {
    const world = driver.world;
    const userContext = world.userTaskContext;

    var handles: [c.B3_STEP_TASK_CAPACITY]?*anyopaque = undefined;
    var waitBatch = false;
    const lastIndex = batch.count - 1;
    base.assert(0 <= lastIndex and lastIndex < c.B3_STEP_TASK_CAPACITY);

    for (batch.tasks[0..usz(lastIndex)], 0..) |*task, i| {
        var handle: ?*anyopaque = null;
        if (driver.enqueueCount < c.B3_MAX_TASKS) {
            handle = world.enqueueTaskFcn.?(task.fcn, task.context, userContext, task.type);
            driver.enqueueCount += 1;
        } else {
            task.fcn.?(task.context);
        }

        if (task.deferred) {
            base.assert(driver.treeTask == null);
            driver.treeTask = handle;
            handles[i] = null;
        } else {
            handles[i] = handle;
            waitBatch = true;
        }
    }

    const lastTask = &batch.tasks[usz(lastIndex)];
    waitBatch = waitBatch or lastTask.deferred == false;
    lastTask.fcn.?(lastTask.context);

    if (driver.useFinish) {
        for (handles[0..usz(lastIndex)]) |handle| {
            if (handle != null) {
                world.finishTaskFcn.?(handle, userContext);
            }
        }
    } else if (waitBatch) {
        c.b3WaitSemaphore(world.stepContext.*.batchSemaphore);
    }

    if (batch.joinCount > 0) {
        if (driver.useFinish) {
            if (driver.treeTask != null) {
                world.finishTaskFcn.?(driver.treeTask, userContext);
            }
        } else {
            c.b3WaitSemaphore(world.stepContext.*.treeSemaphore);
        }

        driver.treeTask = null;
    }
}

pub export fn b3World_Step(worldId: c.b3WorldId, timeStep: f32, subStepCount: c_int) void {
    if (!checkInput(c.b3IsValidFloat(timeStep), "b3IsValidFloat( timeStep )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    if (world.useScheduler) {
        if (world.scheduler == null) {
            world.scheduler = c.b3CreateScheduler(world.workerCount);
            world.userTaskContext = world.scheduler;
        }

        c.b3ResetScheduler(world.scheduler);
    }

    var driver: StepDriver = .{
        .world = world,
        .treeTask = null,
        .enqueueCount = 0,
        .useFinish = world.finishTaskFcn != null,
    };

    var batch = startStep(world, worldId, timeStep, subStepCount, driver.useFinish == false);
    while (batch.count > 0) {
        switch (world.stepContext.*.phase) {
            c.b3_stepCrossPairs,
            c.b3_stepSelfPairs,
            c.b3_stepCollide,
            c.b3_stepSolve,
            c.b3_stepFinalize,
            c.b3_stepBullets,
            c.b3_stepSensors,
            => runTaskBatch(&driver, batch),
            else => base.assert(false),
        }

        batch = continueStepInternal(world);
    }

    base.assert(driver.treeTask == null);
    world.stepContext.*.enqueueCount = driver.enqueueCount;
}

pub export fn b3World_BeginStep(worldId: c.b3WorldId, timeStep: f32, subStepCount: c_int) c.b3TaskBatch {
    if (!checkInput(c.b3IsValidFloat(timeStep), "b3IsValidFloat( timeStep )", @src())) return .{};

    const world = b3GetWorldFromId(worldId);
    base.assert(world.locked == false);
    if (world.locked) {
        return .{};
    }

    return startStep(world, worldId, timeStep, subStepCount, false);
}

pub export fn b3World_ContinueStep(worldId: c.b3WorldId) c.b3TaskBatch {
    const world = b3GetWorldFromId(worldId);
    const context: *c.b3StepContext = world.stepContext;
    base.assert(world.locked and context.phase != c.b3_stepIdle);
    if (context.phase == c.b3_stepIdle) {
        return .{};
    }

    return continueStepInternal(world);
}

const DrawContext = struct {
    world: *c.b3World,
    draw: *c.b3DebugDraw,
};

fn drawQueryCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;
    const shapeId = userDataId(userData);

    const drawContext: *DrawContext = @ptrCast(@alignCast(context));
    const world = drawContext.world;
    const draw = drawContext.draw;

    const shape = array.get(&world.shapes, shapeId);
    base.assert(shape.id == shapeId);

    c.b3SetBit(&world.debugBodySet, @bitCast(shape.bodyId));

    if (draw.drawShapes) {
        const body = array.get(&world.bodies, shape.bodyId);
        const bodySim = c.b3GetBodySim(world, body);

        var color: c.b3HexColor = undefined;

        const surfaceMaterial = shapeMaterials(shape);
        if (surfaceMaterial[0].customColor != 0) {
            // May already carry a packed material preset, pass through unchanged
            color = surfaceMaterial[0].customColor;
        } else {
            // Hue carries the state, material carries its energy. Calm matte for the
            // resting masses, glossy for fast bodies, metallic for the driven kinematic.
            // Diagnostic states keep a saturated hue and the default material so they pop.
            var rgb: c.b3HexColor = undefined;
            var material: c.b3DebugMaterial = c.b3_debugMaterialDefault;

            if (body.type == c.b3_dynamicBody and body.mass == 0.0) {
                // Bad body
                rgb = c.b3_colorRed;
            } else if (body.setIndex == c.b3_disabledSet) {
                rgb = c.b3_colorSlateGray;
            } else if (shape.sensorIndex != c.B3_NULL_INDEX) {
                rgb = c.b3_colorWheat;
            } else if (bodySim.*.flags & hadTimeOfImpactFlag != 0) {
                rgb = c.b3_colorLime;
            } else if ((bodySim.*.flags & isBulletFlag) != 0 and body.setIndex == c.b3_awakeSet) {
                rgb = c.b3_colorTurquoise;
            } else if (body.flags & isSpeedCappedFlag != 0) {
                rgb = c.b3_colorYellow;
            } else if (bodySim.*.flags & isFastFlag != 0) {
                rgb = c.b3_colorOrange;
                material = c.b3_debugMaterialGlossy;
            } else if (body.type == c.b3_staticBody) {
                rgb = c.b3_colorDarkGray;
                material = c.b3_debugMaterialMatte;
            } else if (body.type == c.b3_kinematicBody) {
                if (body.setIndex == c.b3_awakeSet) {
                    rgb = c.b3_colorSteelBlue;
                    material = c.b3_debugMaterialMetallic;
                } else {
                    rgb = c.b3_colorLightSteelBlue;
                    material = c.b3_debugMaterialMatte;
                }
            } else if (body.setIndex == c.b3_awakeSet) {
                rgb = c.b3_colorTan;
                material = c.b3_debugMaterialSoft;
            } else {
                rgb = c.b3_colorLightSlateGray;
                material = c.b3_debugMaterialDead;
            }

            color = c.b3MakeDebugColor(rgb, material);
        }

        if (shape.userShape == null and world.createDebugShape != null) {
            var debugShape: c.b3DebugShape = std.mem.zeroes(c.b3DebugShape);
            debugShape.shapeId = .{
                .world0 = world.worldId,
                .index1 = shapeId + 1,
                .generation = shape.generation,
            };
            debugShape.type = shape.type;

            switch (shape.type) {
                c.b3_capsuleShape => {
                    debugShape.unnamed_0.capsule = &shape.unnamed_0.capsule;
                    shape.userShape = world.createDebugShape.?(&debugShape, world.userDebugShapeContext);
                },
                c.b3_compoundShape => {
                    debugShape.unnamed_0.compound = shape.unnamed_0.compound;
                    shape.userShape = world.createDebugShape.?(&debugShape, world.userDebugShapeContext);
                },
                c.b3_heightShape => {
                    debugShape.unnamed_0.heightField = shape.unnamed_0.heightField;
                    shape.userShape = world.createDebugShape.?(&debugShape, world.userDebugShapeContext);
                },
                c.b3_hullShape => {
                    debugShape.unnamed_0.hull = shape.unnamed_0.hull;
                    shape.userShape = world.createDebugShape.?(&debugShape, world.userDebugShapeContext);
                },
                c.b3_meshShape => {
                    debugShape.unnamed_0.mesh = &shape.unnamed_0.mesh;
                    shape.userShape = world.createDebugShape.?(&debugShape, world.userDebugShapeContext);
                },
                c.b3_sphereShape => {
                    debugShape.unnamed_0.sphere = &shape.unnamed_0.sphere;
                    shape.userShape = world.createDebugShape.?(&debugShape, world.userDebugShapeContext);
                },
                else => base.assert(false),
            }
        }

        if (shape.userShape != null) {
            draw.DrawShapeFcn.?(shape.userShape, bodySim.*.transform, color, draw.context);
        }
    }

    if (draw.drawBounds) {
        draw.DrawBoundsFcn.?(world.fatAABBs.data[usz(shapeId)], c.b3_colorGold, draw.context);
    }

    return true;
}

pub export fn b3World_Draw(worldId: c.b3WorldId, draw: *c.b3DebugDraw, maskBits: u64) void {
    if (!checkInput(c.b3IsValidAABB(draw.drawingBounds), "b3IsValidAABB( draw->drawingBounds )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    const lengthScale = c.b3GetLengthUnitsPerMeter();
    const axisScale = 0.3 * lengthScale;
    const farColor: c.b3HexColor = c.b3_colorDarkBlue;
    const speculativeColor: c.b3HexColor = c.b3_colorBlue;
    const addColor: c.b3HexColor = c.b3_colorLimeGreen;
    const persistColor: c.b3HexColor = c.b3_colorLightBlue;
    // b3HexColor normalColors[3] = { b3_colorLightGray, b3_colorLightSalmon, b3_colorLightSeaGreen };
    const impulseColor: c.b3HexColor = c.b3_colorMagenta;
    const frictionColor: c.b3HexColor = c.b3_colorYellow;

    const graphColors = [graph_color_count]c.b3HexColor{
        c.b3_colorRed,    c.b3_colorOrange, c.b3_colorYellow,    c.b3_colorGreen,     c.b3_colorCyan,     c.b3_colorBlue,
        c.b3_colorViolet, c.b3_colorPink,   c.b3_colorChocolate, c.b3_colorGoldenRod, c.b3_colorCoral,    c.b3_colorRosyBrown,
        c.b3_colorAqua,   c.b3_colorPeru,   c.b3_colorLime,      c.b3_colorGold,      c.b3_colorPlum,     c.b3_colorSnow,
        c.b3_colorTeal,   c.b3_colorKhaki,  c.b3_colorSalmon,    c.b3_colorPeachPuff, c.b3_colorHoneyDew, c.b3_colorBlack,
    };

    const bodyCapacity = c.b3GetIdCapacity(&world.bodyIdPool);
    c.b3SetBitCountAndClear(&world.debugBodySet, @bitCast(bodyCapacity));

    const jointCapacity = c.b3GetIdCapacity(&world.jointIdPool);
    c.b3SetBitCountAndClear(&world.debugJointSet, @bitCast(jointCapacity));

    const contactCapacity = c.b3GetIdCapacity(&world.contactIdPool);
    c.b3SetBitCountAndClear(&world.debugContactSet, @bitCast(contactCapacity));

    const islandCapacity = c.b3GetIdCapacity(&world.islandIdPool);
    c.b3SetBitCountAndClear(&world.debugIslandSet, @bitCast(islandCapacity));

    var drawContext: DrawContext = .{ .world = world, .draw = draw };

    for (&world.broadPhase.trees) |*tree| {
        _ = c.b3DynamicTree_Query(tree, draw.drawingBounds, maskBits, false, &drawQueryCallback, &drawContext);
    }

    const wordCount = world.debugBodySet.blockCount;
    const bits = world.debugBodySet.bits;
    var wordIndex: u32 = 0;
    while (wordIndex < wordCount) : (wordIndex += 1) {
        var word = bits[wordIndex];
        while (word != 0) {
            const ctz = ctz64(word);
            const bodyId: c_int = @intCast(64 * wordIndex + ctz);

            const body = array.get(&world.bodies, bodyId);
            const bodySim = c.b3GetBodySim(world, body);

            if (draw.drawBodyNames and body.nameId != c.B3_NULL_NAME) {
                const offset: c.b3Vec3 = .{ .x = 0.05, .y = 0.05, .z = 0.05 };
                const transform: c.b3WorldTransform = .{ .p = bodySim.*.center, .q = bodySim.*.transform.q };
                const p = c.b3TransformWorldPoint(transform, offset);
                const name = c.b3FindName(&world.names, body.nameId);
                if (name != null) {
                    draw.DrawStringFcn.?(p, name, c.b3_colorWhite, draw.context);
                }
            }

            if (draw.drawMass) {
                const transform: c.b3WorldTransform = .{ .p = bodySim.*.center, .q = bodySim.*.transform.q };
                draw.DrawTransformFcn.?(transform, draw.context);

                if (body.type == c.b3_dynamicBody) {
                    const offset: c.b3Vec3 = .{ .x = 0.05, .y = 0.05, .z = 0.05 };
                    const p = c.b3TransformWorldPoint(transform, offset);
                    var buffer: [32]u8 = undefined;
                    _ = c.snprintf(&buffer, 32, "%.2f", @as(f64, body.mass));
                    draw.DrawStringFcn.?(p, &buffer, c.b3_colorWhite, draw.context);
                }
            }

            if (draw.drawSleep) {
                const bodyState = c.b3GetBodyState(world, body);

                if (bodyState != null) {
                    const colors = [4]c.b3HexColor{ c.b3_colorBlue, c.b3_colorSkyBlue, c.b3_colorOrange, c.b3_colorRed };

                    var color: c.b3HexColor = c.b3_colorBlack;
                    if (body.sleepThreshold > 0.0) {
                        const ratio = body.sleepVelocity / body.sleepThreshold;
                        const index = c.b3ClampInt(@intFromFloat(ratio), 0, 3);
                        color = colors[usz(index)];
                    }

                    const center = bodySim.*.center;
                    draw.DrawPointFcn.?(center, 10.0, color, draw.context);

                    const offset: c.b3Vec3 = .{ .x = 0.1, .y = 0.1, .z = 0.1 };
                    const p = c.b3OffsetPos(center, offset);

                    var buffer: [32]u8 = undefined;
                    _ = c.snprintf(&buffer, 32, "  %.3f", @as(f64, body.sleepVelocity));
                    draw.DrawStringFcn.?(p, &buffer, color, draw.context);
                }
            }

            if (draw.drawJoints) {
                var jointKey = body.headJointKey;
                while (jointKey != c.B3_NULL_INDEX) {
                    const jointId = jointKey >> 1;
                    const edgeIndex = jointKey & 1;
                    const joint = array.get(&world.joints, jointId);

                    // avoid double draw
                    if (c.b3GetBit(&world.debugJointSet, @bitCast(jointId)) == false) {
                        c.b3DrawJoint(draw, world, joint);
                        c.b3SetBit(&world.debugJointSet, @bitCast(jointId));
                    }

                    jointKey = joint.edges[usz(edgeIndex)].nextKey;
                }
            }

            const speculative = speculativeDistance();
            if (draw.drawContacts and body.type == c.b3_dynamicBody and body.setIndex == c.b3_awakeSet) {
                var contactKey = body.headContactKey;
                while (contactKey != c.B3_NULL_INDEX) {
                    const contactId = contactKey >> 1;
                    const edgeIndex = contactKey & 1;
                    const contact = array.get(&world.contacts, contactId);
                    contactKey = contact.edges[usz(edgeIndex)].nextKey;

                    if (contact.setIndex != c.b3_awakeSet or contact.colorIndex == c.B3_NULL_INDEX) {
                        continue;
                    }

                    // avoid double draw
                    if (c.b3GetBit(&world.debugContactSet, @bitCast(contactId)) == false) {
                        const bodyA = array.get(&world.bodies, contact.edges[0].bodyId);
                        const bodySimA = c.b3GetBodySim(world, bodyA);
                        const bodyB = array.get(&world.bodies, contact.edges[1].bodyId);
                        const bodySimB = c.b3GetBodySim(world, bodyB);

                        for (contact.manifolds[0..usz(contact.manifoldCount)]) |*manifold| {
                            base.assert(manifold.pointCount > 0);

                            const normal = manifold.normal;

                            // Average the anchors not the world points so the friction center stays exact far from the origin
                            const contactCenter = if (draw.drawAnchorA) bodySimA.*.center else bodySimB.*.center;
                            var frictionAnchor = c.b3Vec3_zero;
                            var totalWeight: f32 = 0.0;
                            const invTau = 1.0 / speculativeDistance();

                            for (manifold.points[0..usz(manifold.pointCount)]) |*mp| {
                                var buffer: [32]u8 = undefined;

                                const anchor = if (draw.drawAnchorA) mp.anchorA else mp.anchorB;
                                const p = c.b3OffsetPos(contactCenter, anchor);

                                // See similar friction anchor weights in b3PrepareContacts_Mesh.
                                const weight = c.b3ClampFloat(2.0 - mp.separation * invTau, c.B3_MIN_FRICTION_WEIGHT, 1.0);
                                frictionAnchor = c.b3MulAdd(frictionAnchor, weight, anchor);
                                totalWeight += weight;

                                if (draw.drawContactNormals) {
                                    const p1 = p;
                                    const p2 = c.b3OffsetPos(p1, c.b3MulSV(axisScale, normal));
                                    draw.DrawSegmentFcn.?(p1, p2, c.b3_colorLightGray, draw.context);

                                    _ = c.snprintf(&buffer, buffer.len, "   %.2f", @as(f64, 100.0 * mp.separation));
                                    draw.DrawStringFcn.?(p, &buffer, c.b3_colorWhite, draw.context);
                                } else if (draw.drawContactForces) {
                                    // Hack inv_dt for single step debugging
                                    const inv_dt: f32 = if (world.inv_dt > 0.0) world.inv_dt else 60.0;
                                    const force = mp.totalNormalImpulse * inv_dt;
                                    const p1 = p;
                                    const p2 = c.b3OffsetPos(p1, c.b3MulSV(draw.forceScale * force, normal));
                                    draw.DrawSegmentFcn.?(p1, p2, impulseColor, draw.context);
                                    _ = c.snprintf(&buffer, buffer.len, "  %.1f", @as(f64, force));
                                    draw.DrawStringFcn.?(p1, &buffer, c.b3_colorWhite, draw.context);
                                } else if (draw.drawContactFeatures) {
                                    _ = c.snprintf(&buffer, buffer.len, "   %#X", mp.featureId);
                                    draw.DrawStringFcn.?(p, &buffer, c.b3_colorWhite, draw.context);
                                }

                                if (draw.drawGraphColors) {
                                    // graph color
                                    const pointSize: f32 = if (contact.colorIndex == c.B3_OVERFLOW_INDEX) 15.0 else 10.0;
                                    draw.DrawPointFcn.?(p, pointSize, graphColors[usz(contact.colorIndex)], draw.context);
                                    // g_draw.DrawString(point->position, "%d", point->color);
                                } else if (mp.persisted == false) {
                                    // Add
                                    draw.DrawPointFcn.?(p, 20.0, addColor, draw.context);
                                } else if (mp.separation > speculative) {
                                    // Speculative
                                    draw.DrawPointFcn.?(p, 10.0, farColor, draw.context);
                                } else if (mp.separation > 0.0) {
                                    // Speculative
                                    draw.DrawPointFcn.?(p, 10.0, speculativeColor, draw.context);
                                } else {
                                    // Persist
                                    draw.DrawPointFcn.?(p, 10.0, persistColor, draw.context);
                                }
                            }

                            if (draw.drawContactForces) {
                                // Hack inv_dt for single step debugging
                                const inv_dt: f32 = if (world.inv_dt > 0.0) world.inv_dt else 60.0;
                                frictionAnchor = c.b3MulSV(1.0 / totalWeight, frictionAnchor);
                                var p1 = c.b3OffsetPos(contactCenter, frictionAnchor);
                                const frictionForce = c.b3MulSV(0.5 * inv_dt, manifold.frictionImpulse);
                                const p2 = c.b3OffsetPos(p1, c.b3MulSV(draw.forceScale, frictionForce));
                                draw.DrawSegmentFcn.?(p1, p2, frictionColor, draw.context);
                                draw.DrawPointFcn.?(p1, 5.0, frictionColor, draw.context);

                                p1 = c.b3OffsetPos(p1, c.b3MulSV(0.05 * lengthScale, normal));
                                var buffer: [32]u8 = undefined;
                                _ = c.snprintf(&buffer, buffer.len, "%.2f", @as(f64, c.b3Length(frictionForce)));
                                draw.DrawStringFcn.?(p1, &buffer, c.b3_colorWhite, draw.context);
                            }
                        }

                        c.b3SetBit(&world.debugContactSet, @bitCast(contactId));
                    }

                    contactKey = contact.edges[usz(edgeIndex)].nextKey;
                }
            }

            if (draw.drawIslands) {
                const islandId = body.islandId;
                if (islandId != c.B3_NULL_INDEX and c.b3GetBit(&world.debugIslandSet, @bitCast(islandId)) == false) {
                    const island = &world.islands.data[usz(islandId)];
                    if (island.setIndex == c.B3_NULL_INDEX) {
                        // As in the C, this skips the bit clear below and revisits the same body.
                        continue;
                    }

                    var shapeCount: c_int = 0;
                    var aabb: c.b3AABB = .{
                        .lowerBound = .{ .x = flt_max, .y = flt_max, .z = flt_max },
                        .upperBound = .{ .x = -flt_max, .y = -flt_max, .z = -flt_max },
                    };

                    for (items(&island.bodies)) |islandBodyId| {
                        const islandBody = array.get(&world.bodies, islandBodyId);
                        var shapeId = islandBody.headShapeId;
                        while (shapeId != c.B3_NULL_INDEX) {
                            const shape = array.get(&world.shapes, shapeId);
                            aabb = c.b3AABB_Union(aabb, world.fatAABBs.data[usz(shapeId)]);
                            shapeCount += 1;
                            shapeId = shape.nextShapeId;
                        }
                    }

                    if (shapeCount > 0) {
                        draw.DrawBoundsFcn.?(aabb, c.b3_colorOrangeRed, draw.context);
                    }

                    c.b3SetBit(&world.debugIslandSet, @bitCast(islandId));
                }
            }

            // Clear the smallest set bit
            word = word & (word - 1);
        }
    }

    var buffer: [32]u8 = @splat(0);
    const lengthUnits = c.b3GetLengthUnitsPerMeter();
    const offset: c.b3Vec3 = .{ .x = 0.002 * lengthUnits, .y = 0.002 * lengthUnits, .z = 0.002 * lengthUnits };
    for (world.taskContexts.data[0..usz(world.workerCount)]) |*taskContext| {
        for (taskContext.points[0..usz(taskContext.pointCount)]) |*point| {
            const p = point.p;
            draw.DrawPointFcn.?(p, 5.0, point.color, draw.context);
            _ = c.snprintf(&buffer, 32, "   %d, %.2f", point.label, @as(f64, point.value));
            const ps = c.b3OffsetPos(p, offset);
            draw.DrawStringFcn.?(ps, &buffer, point.color, draw.context);
        }

        for (taskContext.lines[0..usz(taskContext.lineCount)]) |*line| {
            const p1 = line.p1;
            const p2 = line.p2;
            draw.DrawSegmentFcn.?(p1, p2, line.color, draw.context);
            draw.DrawPointFcn.?(p1, 10.0, line.color, draw.context);
            _ = c.snprintf(&buffer, 32, "%d", line.label);
            const ps = c.b3OffsetPos(p1, offset);
            draw.DrawStringFcn.?(ps, &buffer, line.color, draw.context);
        }
    }
}

pub export fn b3World_GetBounds(worldId: c.b3WorldId) c.b3AABB {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return std.mem.zeroes(c.b3AABB);

    var worldBounds: c.b3AABB = std.mem.zeroes(c.b3AABB);
    var haveBounds = false;

    for (&world.broadPhase.trees) |*tree| {
        if (c.b3DynamicTree_GetProxyCount(tree) == 0) {
            continue;
        }

        const bounds = c.b3DynamicTree_GetRootBounds(tree);

        if (haveBounds) {
            worldBounds = c.b3AABB_Union(worldBounds, bounds);
        } else {
            worldBounds = bounds;
            haveBounds = true;
        }
    }

    return worldBounds;
}

pub export fn b3World_GetBodyEvents(worldId: c.b3WorldId) c.b3BodyEvents {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return .{};

    return .{ .moveEvents = world.bodyMoveEvents.data, .moveCount = world.bodyMoveEvents.count };
}

pub export fn b3World_GetSensorEvents(worldId: c.b3WorldId) c.b3SensorEvents {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return .{};

    // Careful to use previous buffer
    const endEventArrayIndex = usz(1 - world.endEventArrayIndex);

    return .{
        .beginEvents = world.sensorBeginEvents.data,
        .endEvents = world.sensorEndEvents[endEventArrayIndex].data,
        .beginCount = world.sensorBeginEvents.count,
        .endCount = world.sensorEndEvents[endEventArrayIndex].count,
    };
}

pub export fn b3World_GetContactEvents(worldId: c.b3WorldId) c.b3ContactEvents {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return .{};

    // Careful to use previous buffer
    const endEventArrayIndex = usz(1 - world.endEventArrayIndex);

    return .{
        .beginEvents = world.contactBeginEvents.data,
        .endEvents = world.contactEndEvents[endEventArrayIndex].data,
        .hitEvents = world.contactHitEvents.data,
        .beginCount = world.contactBeginEvents.count,
        .endCount = world.contactEndEvents[endEventArrayIndex].count,
        .hitCount = world.contactHitEvents.count,
    };
}

pub export fn b3World_GetJointEvents(worldId: c.b3WorldId) c.b3JointEvents {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return .{};

    return .{ .jointEvents = world.jointEvents.data, .count = world.jointEvents.count };
}

pub export fn b3World_IsValid(id: c.b3WorldId) bool {
    if (id.index1 < 1 or c.B3_MAX_WORLDS < id.index1) {
        return false;
    }

    const world = &b3_worlds[id.index1 - 1];

    if (world.worldId != id.index1 - 1) {
        // world is not allocated
        return false;
    }

    return id.generation == world.generation;
}

pub export fn b3Body_IsValid(id: c.b3BodyId) bool {
    if (c.B3_MAX_WORLDS <= id.world0) {
        // invalid world
        return false;
    }

    const world = &b3_worlds[id.world0];
    if (world.worldId != id.world0) {
        // world is free
        return false;
    }

    if (id.index1 < 1 or world.bodies.count < id.index1) {
        // invalid index
        return false;
    }

    const body = &world.bodies.data[usz(id.index1 - 1)];
    if (body.setIndex == c.B3_NULL_INDEX) {
        // this was freed
        return false;
    }

    base.assert(body.localIndex != c.B3_NULL_INDEX);

    if (body.generation != id.generation) {
        // this id is orphaned
        return false;
    }

    return true;
}

pub export fn b3Shape_IsValid(id: c.b3ShapeId) bool {
    if (c.B3_MAX_WORLDS <= id.world0) {
        return false;
    }

    const world = &b3_worlds[id.world0];
    if (world.worldId != id.world0) {
        // world is free
        return false;
    }

    const shapeId = id.index1 - 1;
    if (shapeId < 0 or world.shapes.count <= shapeId) {
        return false;
    }

    const shape = &world.shapes.data[usz(shapeId)];
    if (shape.id == c.B3_NULL_INDEX) {
        // shape is free
        return false;
    }

    base.assert(shape.id == shapeId);

    return id.generation == shape.generation;
}

pub export fn b3Joint_IsValid(id: c.b3JointId) bool {
    if (c.B3_MAX_WORLDS <= id.world0) {
        return false;
    }

    const world = &b3_worlds[id.world0];
    if (world.worldId != id.world0) {
        // world is free
        return false;
    }

    const jointId = id.index1 - 1;
    if (jointId < 0 or world.joints.count <= jointId) {
        return false;
    }

    const joint = &world.joints.data[usz(jointId)];
    if (joint.jointId == c.B3_NULL_INDEX) {
        // joint is free
        return false;
    }

    base.assert(joint.jointId == jointId);

    return id.generation == joint.generation;
}

pub export fn b3Contact_IsValid(id: c.b3ContactId) bool {
    if (c.B3_MAX_WORLDS <= id.world0) {
        return false;
    }

    const world = &b3_worlds[id.world0];
    if (world.worldId != id.world0) {
        // world is free
        return false;
    }

    const contactId = id.index1 - 1;
    if (contactId < 0 or world.contacts.count <= contactId) {
        return false;
    }

    const contact = &world.contacts.data[usz(contactId)];
    if (contact.contactId == c.B3_NULL_INDEX) {
        // contact is free
        return false;
    }

    base.assert(contact.contactId == contactId);

    return id.generation == contact.generation;
}

pub export fn b3World_EnableSleeping(worldId: c.b3WorldId, flag: bool) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    if (flag == world.enableSleep) {
        return;
    }

    rec(world, "WorldEnableSleeping", .{ .world = worldId, .flag = flag });

    world.enableSleep = flag;

    if (flag == false) {
        const setCount = c.b3GetSolverSetCount(world);
        var i: c_int = c.b3_firstSleepingSet;
        while (i < setCount) : (i += 1) {
            const set = c.b3GetSolverSet(world, i);
            if (set.*.bodySims.count > 0) {
                c.b3WakeSolverSet(world, i);
            }
        }
    }
}

pub export fn b3World_IsSleepingEnabled(worldId: c.b3WorldId) bool {
    return b3GetWorldFromId(worldId).enableSleep;
}

pub export fn b3World_EnableWarmStarting(worldId: c.b3WorldId, flag: bool) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldEnableWarmStarting", .{ .world = worldId, .flag = flag });

    world.enableWarmStarting = flag;
}

pub export fn b3World_IsWarmStartingEnabled(worldId: c.b3WorldId) bool {
    return b3GetWorldFromId(worldId).enableWarmStarting;
}

pub export fn b3World_EnableSSE2Fallback(worldId: c.b3WorldId, flag: bool) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    world.simdWidth = if (flag) 4 else c.b3GetSIMDWidth();
}

pub export fn b3World_GetAwakeBodyCount(worldId: c.b3WorldId) c_int {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return 0;
    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    return awakeSet.*.bodySims.count;
}

pub export fn b3World_EnableContinuous(worldId: c.b3WorldId, flag: bool) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldEnableContinuous", .{ .world = worldId, .flag = flag });

    world.enableContinuous = flag;
}

pub export fn b3World_IsContinuousEnabled(worldId: c.b3WorldId) bool {
    return b3GetWorldFromId(worldId).enableContinuous;
}

pub export fn b3World_SetRestitutionThreshold(worldId: c.b3WorldId, value: f32) void {
    if (!checkInput(c.b3IsValidFloat(value), "b3IsValidFloat( value )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldSetRestitutionThreshold", .{ .world = worldId, .value = value });

    world.restitutionThreshold = c.b3ClampFloat(value, 0.0, flt_max);
}

pub export fn b3World_GetRestitutionThreshold(worldId: c.b3WorldId) f32 {
    return b3GetWorldFromId(worldId).restitutionThreshold;
}

pub export fn b3World_SetRestitutionIterations(worldId: c.b3WorldId, iterations: c_int) void {
    if (!checkInput(iterations >= 0, "iterations >= 0", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    const clamped = c.b3ClampInt(iterations, 0, c.B3_MAX_RESTITUTION_ITERATIONS);
    if (clamped == world.restitutionIterations) {
        return;
    }

    rec(world, "WorldSetRestitutionIterations", .{ .world = worldId, .iterations = clamped });

    world.restitutionIterations = clamped;
}

pub export fn b3World_GetRestitutionIterations(worldId: c.b3WorldId) c_int {
    return b3GetWorldFromId(worldId).restitutionIterations;
}

pub export fn b3World_EnableRestitutionPropagation(worldId: c.b3WorldId, flag: bool) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    if (flag == world.enableRestitutionPropagation) {
        return;
    }

    rec(world, "WorldEnableRestitutionPropagation", .{ .world = worldId, .flag = flag });

    world.enableRestitutionPropagation = flag;
}

pub export fn b3World_IsRestitutionPropagationEnabled(worldId: c.b3WorldId) bool {
    return b3GetWorldFromId(worldId).enableRestitutionPropagation;
}

pub export fn b3World_SetHitEventThreshold(worldId: c.b3WorldId, value: f32) void {
    if (!checkInput(c.b3IsValidFloat(value), "b3IsValidFloat( value )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldSetHitEventThreshold", .{ .world = worldId, .value = value });

    world.hitEventThreshold = c.b3ClampFloat(value, 0.0, flt_max);
}

pub export fn b3World_GetHitEventThreshold(worldId: c.b3WorldId) f32 {
    return b3GetWorldFromId(worldId).hitEventThreshold;
}

pub export fn b3World_SetContactTuning(worldId: c.b3WorldId, hertz: f32, dampingRatio: f32, contactSpeed: f32) void {
    if (!checkInput(c.b3IsValidFloat(hertz), "b3IsValidFloat( hertz )", @src())) return;
    if (!checkInput(c.b3IsValidFloat(dampingRatio), "b3IsValidFloat( dampingRatio )", @src())) return;
    if (!checkInput(c.b3IsValidFloat(contactSpeed), "b3IsValidFloat( contactSpeed )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldSetContactTuning", .{ .world = worldId, .hertz = hertz, .dampingRatio = dampingRatio, .contactSpeed = contactSpeed });

    world.contactHertz = c.b3ClampFloat(hertz, 0.0, flt_max);
    world.contactDampingRatio = c.b3ClampFloat(dampingRatio, 0.0, flt_max);
    world.contactSpeed = c.b3ClampFloat(contactSpeed, 0.0, flt_max);
}

pub export fn b3World_SetContactRecycleDistance(worldId: c.b3WorldId, recycleDistance: f32) void {
    if (!checkInput(c.b3IsValidFloat(recycleDistance), "b3IsValidFloat( recycleDistance )", @src())) return;

    const world = b3GetWorldFromId(worldId);
    base.assert(world.locked == false);
    if (world.locked) {
        return;
    }

    rec(world, "WorldSetContactRecycleDistance", .{ .world = worldId, .recycleDistance = recycleDistance });

    world.contactRecycleDistance = c.b3ClampFloat(recycleDistance, 0.0, flt_max);
}

pub export fn b3World_GetContactRecycleDistance(worldId: c.b3WorldId) f32 {
    return b3GetWorldFromId(worldId).contactRecycleDistance;
}

pub export fn b3World_SetMaximumLinearSpeed(worldId: c.b3WorldId, maximumLinearSpeed: f32) void {
    if (!checkInput(c.b3IsValidFloat(maximumLinearSpeed) and maximumLinearSpeed > 0.0, "b3IsValidFloat( maximumLinearSpeed ) && maximumLinearSpeed > 0.0f", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldSetMaximumLinearSpeed", .{ .world = worldId, .maximumLinearSpeed = maximumLinearSpeed });

    world.maxLinearSpeed = maximumLinearSpeed;
}

pub export fn b3World_GetMaximumLinearSpeed(worldId: c.b3WorldId) f32 {
    return b3GetWorldFromId(worldId).maxLinearSpeed;
}

pub export fn b3World_SetIsotropicInertiaTolerance(worldId: c.b3WorldId, tolerance: f32) void {
    if (!checkInput(c.b3IsValidFloat(tolerance), "b3IsValidFloat( tolerance )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldSetIsotropicInertiaTolerance", .{ .world = worldId, .tolerance = tolerance });

    world.isotropicInertiaTolerance = c.b3ClampFloat(tolerance, 0.0, 1.0);
}

pub export fn b3World_GetIsotropicInertiaTolerance(worldId: c.b3WorldId) f32 {
    return b3GetWorldFromId(worldId).isotropicInertiaTolerance;
}

pub export fn b3World_GetProfile(worldId: c.b3WorldId) c.b3Profile {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return std.mem.zeroes(c.b3Profile);
    return world.profile;
}

pub export fn b3World_GetMaxCapacity(worldId: c.b3WorldId) c.b3Capacity {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return std.mem.zeroes(c.b3Capacity);
    return world.maxCapacity;
}

pub export fn b3World_SetUserData(worldId: c.b3WorldId, userData: ?*anyopaque) void {
    b3GetWorldFromId(worldId).userData = userData;
}

pub export fn b3World_GetUserData(worldId: c.b3WorldId) ?*anyopaque {
    return b3GetWorldFromId(worldId).userData;
}

pub export fn b3World_SetFrictionCallback(worldId: c.b3WorldId, callback: ?*const c.b3FrictionCallback) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    world.frictionCallback = if (callback != null) callback else &defaultFrictionCallback;
}

pub export fn b3World_SetRestitutionCallback(worldId: c.b3WorldId, callback: ?*const c.b3RestitutionCallback) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    world.restitutionCallback = if (callback != null) callback else &defaultRestitutionCallback;
}

pub export fn b3World_SetWorkerCount(worldId: c.b3WorldId, count: c_int) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    const clampedCount = c.b3ClampInt(count, 1, c.B3_MAX_WORKERS);

    if (clampedCount == world.workerCount) {
        return;
    }

    if (world.enqueueTaskFcn == &defaultAddTaskFcn and clampedCount > 1) {
        world.useScheduler = true;
        world.enqueueTaskFcn = &c.b3SchedulerEnqueueTask;
        world.finishTaskFcn = &c.b3SchedulerFinishTask;
    }

    destroyWorkerContexts(world);
    world.workerCount = clampedCount;
    createWorkerContexts(world);

    if (world.scheduler != null) {
        // The scheduler will be recreated on the next world step.
        c.b3DestroyScheduler(world.scheduler);
        world.scheduler = null;
        world.userTaskContext = null;
    }
}

pub export fn b3World_GetWorkerCount(worldId: c.b3WorldId) c_int {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return 0;

    return world.workerCount;
}

pub export fn b3World_StartRecording(worldId: c.b3WorldId, recording: ?*c.b3Recording) void {
    // Must be a step boundary, so refuse a locked world
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    if (recording == null or world.recording != null) {
        return;
    }

    c.b3StartRecordingIntoBuffer(world, recording);
}

pub export fn b3World_StopRecording(worldId: c.b3WorldId) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    c.b3StopRecordingInternal(world);
}

// Declared in box3d.h but never defined upstream, so no build of Box3D exported it and any
// caller got an unresolved symbol. Implemented here to match the documented behaviour:
// "Dump shape bounds to box3d_bounds.txt".
pub export fn b3World_DumpShapeBounds(worldId: c.b3WorldId, @"type": c.b3BodyType) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    const file = c.fopen("box3d_bounds.txt", "w");
    if (file == null) {
        c.b3Log("b3World_DumpShapeBounds: could not open box3d_bounds.txt for writing");
        return;
    }

    _ = c.fprintf(file, "shapeId,bodyId,shapeType,lowerX,lowerY,lowerZ,upperX,upperY,upperZ\n");

    var dumped: c_int = 0;

    for (items(&world.shapes)) |*shape| {
        // The shape array is a free list; unallocated slots carry a null id.
        if (shape.id == c.B3_NULL_INDEX) {
            continue;
        }

        const body = array.get(&world.bodies, shape.bodyId);
        if (body.type != @"type") {
            continue;
        }

        const aabb = shape.aabb;
        _ = c.fprintf(file, "%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", shape.id, shape.bodyId, @as(c_int, @bitCast(shape.type)), //
            @as(f64, aabb.lowerBound.x), @as(f64, aabb.lowerBound.y), @as(f64, aabb.lowerBound.z), //
            @as(f64, aabb.upperBound.x), @as(f64, aabb.upperBound.y), @as(f64, aabb.upperBound.z));
        dumped += 1;
    }

    _ = c.fclose(file);

    c.b3Log("b3World_DumpShapeBounds: wrote %d shape bounds to box3d_bounds.txt", dumped);
}

/// (uint64_t)x for a C int: sign extends, then reinterprets.
fn widen(x: c_int) u64 {
    return @bitCast(@as(i64, x));
}

/// (int)x for a wider unsigned value: keeps the low 32 bits.
fn narrow(x: u64) c_int {
    return @bitCast(@as(u32, @truncate(x)));
}

fn getWorldByteCount(world: *c.b3World, log: bool) u64 {
    var total: u64 = 0;

    // id pools
    const bodyIdBytes = c.b3GetIdBytes(&world.bodyIdPool);
    const solverSetIdBytes = c.b3GetIdBytes(&world.solverSetIdPool);
    const jointIdBytes = c.b3GetIdBytes(&world.jointIdPool);
    const contactIdBytes = c.b3GetIdBytes(&world.contactIdPool);
    const islandIdBytes = c.b3GetIdBytes(&world.islandIdPool);
    const shapeIdBytes = c.b3GetIdBytes(&world.shapeIdPool);
    total += widen(bodyIdBytes) + widen(solverSetIdBytes) + widen(jointIdBytes) + widen(contactIdBytes) + widen(islandIdBytes) + widen(shapeIdBytes);

    if (log) {
        c.b3Log("id pools");
        c.b3Log("body ids: %d", bodyIdBytes);
        c.b3Log("solver set ids: %d", solverSetIdBytes);
        c.b3Log("joint ids: %d", jointIdBytes);
        c.b3Log("contact ids: %d", contactIdBytes);
        c.b3Log("island ids: %d", islandIdBytes);
        c.b3Log("shape ids: %d", shapeIdBytes);
    }

    // Islands own per-island body/contact/joint link arrays
    var islandLinkBytes: c_int = 0;
    for (items(&world.islands)) |*island| {
        islandLinkBytes += array.byteCount(&island.bodies);
        islandLinkBytes += array.byteCount(&island.contacts);
        islandLinkBytes += array.byteCount(&island.joints);
    }

    // world arrays
    const bodyArrayBytes = array.byteCount(&world.bodies);
    const solverSetArrayBytes = array.byteCount(&world.sleepingSets);
    const jointArrayBytes = array.byteCount(&world.joints);
    const contactArrayBytes = array.byteCount(&world.contacts);
    const islandArrayBytes = array.byteCount(&world.islands);
    const shapeArrayBytes = array.byteCount(&world.shapes);
    const sensorArrayBytes = array.byteCount(&world.sensors);
    total += widen(bodyArrayBytes) + widen(solverSetArrayBytes) + widen(jointArrayBytes) + widen(contactArrayBytes) + widen(islandArrayBytes) +
        widen(islandLinkBytes) + widen(shapeArrayBytes) + widen(sensorArrayBytes);

    if (log) {
        c.b3Log("world arrays");
        c.b3Log("bodies: %d", bodyArrayBytes);
        c.b3Log("solver sets: %d", solverSetArrayBytes);
        c.b3Log("joints: %d", jointArrayBytes);
        c.b3Log("contacts: %d", contactArrayBytes);
        c.b3Log("islands: %d", islandArrayBytes);
        c.b3Log("island links: %d", islandLinkBytes);
        c.b3Log("shapes: %d", shapeArrayBytes);
        c.b3Log("sensors: %d", sensorArrayBytes);
    }

    // Sensors own overlap tracking arrays. The sensor array is dense.
    var sensorOverlapBytes: c_int = 0;
    for (items(&world.sensors)) |*sensor| {
        sensorOverlapBytes += array.byteCount(&sensor.hits);
        sensorOverlapBytes += array.byteCount(&sensor.overlaps1);
        sensorOverlapBytes += array.byteCount(&sensor.overlaps2);
    }
    total += widen(sensorOverlapBytes);

    if (log) {
        c.b3Log("owned arrays");
        c.b3Log("sensor overlaps: %d", sensorOverlapBytes);
    }

    // Shared hull database. The map owns a combined bucket and metadata allocation
    // plus the small map struct. Each stored key is an owned clone sized by byteCount.
    const hullDatabase = hullMap(world);
    const hullCount = narrow(c.b3HullMap_size(hullDatabase));
    const hullBucketCount = narrow(c.b3HullMap_bucket_count(hullDatabase));
    const hullMapBytes: u64 = c.b3HullMapByteCount(hullDatabase);
    var hullDataBytes: u64 = 0;
    var itr = c.b3HullMap_first(hullDatabase);
    while (c.b3HullMap_is_end(itr) == false) : (itr = c.b3HullMap_next(itr)) {
        hullDataBytes += widen(itr.data.*.key.*.byteCount);
    }
    total += hullMapBytes + hullDataBytes;

    if (log) {
        c.b3Log("hulls");
        c.b3Log("database: %d (%d, %d)", narrow(hullMapBytes), hullCount, hullBucketCount);
        c.b3Log("hull data: %d", narrow(hullDataBytes));
    }

    // broad-phase
    const staticTreeBytes = c.b3DynamicTree_GetByteCount(&world.broadPhase.trees[c.b3_staticBody]);
    const kinematicTreeBytes = c.b3DynamicTree_GetByteCount(&world.broadPhase.trees[c.b3_kinematicBody]);
    const dynamicTreeBytes = c.b3DynamicTree_GetByteCount(&world.broadPhase.trees[c.b3_dynamicBody]);
    const pairSet = &world.broadPhase.pairSet;
    const pairSetBytes = c.b3GetHashSetBytes(pairSet);
    total += widen(staticTreeBytes) + widen(kinematicTreeBytes) + widen(dynamicTreeBytes) + widen(pairSetBytes);

    if (log) {
        c.b3Log("broad-phase");
        c.b3Log("static tree: %d", staticTreeBytes);
        c.b3Log("kinematic tree: %d", kinematicTreeBytes);
        c.b3Log("dynamic tree: %d", dynamicTreeBytes);
        c.b3Log("pairSet: %d (%d, %d)", pairSetBytes, pairSet.count, pairSet.capacity);
    }

    const stepContextBytes: c_int = @sizeOf(c.b3StepContext);
    total += widen(stepContextBytes);

    if (log) {
        c.b3Log("step context: %d", stepContextBytes);
    }

    // Manifold block allocators, one per manifold point count
    var manifoldBlockBytes: c_int = 0;
    for (&world.manifoldAllocators) |*allocator| {
        manifoldBlockBytes += array.byteCount(&allocator.blocks);
        manifoldBlockBytes += allocator.blocks.count * c.B3_BLOCK_SIZE * allocator.elementSize;
    }
    total += widen(manifoldBlockBytes);

    if (log) {
        c.b3Log("manifold allocators");
        c.b3Log("blocks: %d", manifoldBlockBytes);
    }

    // solver sets
    var bodySimCapacity: c_int = 0;
    var bodyStateCapacity: c_int = 0;
    var jointSimCapacity: c_int = 0;
    var contactIndexCapacity: c_int = 0;
    var islandSimCapacity: c_int = 0;
    const solverSetCapacity = c.b3GetSolverSetCount(world);
    var i: c_int = 0;
    while (i < solverSetCapacity) : (i += 1) {
        const set = c.b3GetSolverSet(world, i);
        if (set.*.setIndex == c.B3_NULL_INDEX) {
            continue;
        }

        bodySimCapacity += set.*.bodySims.capacity;
        bodyStateCapacity += set.*.bodyStates.capacity;
        jointSimCapacity += set.*.jointSims.capacity;
        contactIndexCapacity += set.*.contactIndices.capacity;
        islandSimCapacity += set.*.islandSims.capacity;
    }

    const setBodySimBytes = bodySimCapacity * @as(c_int, @sizeOf(c.b3BodySim));
    const setBodyStateBytes = bodyStateCapacity * @as(c_int, @sizeOf(c.b3BodyState));
    const setJointSimBytes = jointSimCapacity * @as(c_int, @sizeOf(c.b3JointSim));
    const setContactSimBytes = contactIndexCapacity * @as(c_int, @sizeOf(c_int));
    const setIslandSimBytes = islandSimCapacity * @as(c_int, @sizeOf(c.b3IslandSim));
    total += widen(setBodySimBytes) + widen(setBodyStateBytes) + widen(setJointSimBytes) + widen(setContactSimBytes) + widen(setIslandSimBytes);

    if (log) {
        c.b3Log("solver sets");
        c.b3Log("body sim: %d", setBodySimBytes);
        c.b3Log("body state: %d", setBodyStateBytes);
        c.b3Log("joint sim: %d", setJointSimBytes);
        c.b3Log("contact sim: %d", setContactSimBytes);
        c.b3Log("island sim: %d", setIslandSimBytes);
    }

    // constraint graph
    var bodyBitSetBytes: c_int = 0;
    var graphContactBytes: c_int = 0;
    var graphJointSimBytes: c_int = 0;
    for (&world.constraintGraph.colors) |*color| {
        bodyBitSetBytes += c.b3GetBitSetBytes(&color.bodySet);
        graphContactBytes += array.byteCount(&color.convexContacts) + array.byteCount(&color.contacts);
        graphJointSimBytes += array.byteCount(&color.jointSims);
    }
    total += widen(bodyBitSetBytes) + widen(graphJointSimBytes) + widen(graphContactBytes);

    if (log) {
        c.b3Log("constraint graph");
        c.b3Log("body bit sets: %d", bodyBitSetBytes);
        c.b3Log("joint sim: %d", graphJointSimBytes);
        c.b3Log("contact sim: %d", graphContactBytes);
    }

    // Per worker task storage and its bit sets
    var taskContextBytes = array.byteCount(&world.taskContexts);
    for (items(&world.taskContexts)) |*taskContext| {
        taskContextBytes += array.byteCount(&taskContext.sensorHits);
        taskContextBytes += array.byteCount(&taskContext.pairKeys);
        taskContextBytes += c.b3GetBitSetBytes(&taskContext.contactStateBitSet);
        taskContextBytes += c.b3GetBitSetBytes(&taskContext.jointStateBitSet);
        taskContextBytes += c.b3GetBitSetBytes(&taskContext.hitEventBitSet);
        taskContextBytes += c.b3GetBitSetBytes(&taskContext.awakeIslandBitSet);
    }

    var sensorTaskContextBytes = array.byteCount(&world.sensorTaskContexts);
    for (items(&world.sensorTaskContexts)) |*taskContext| {
        sensorTaskContextBytes += c.b3GetBitSetBytes(&taskContext.eventBits);
    }
    total += widen(taskContextBytes) + widen(sensorTaskContextBytes);

    if (log) {
        c.b3Log("task contexts");
        c.b3Log("worker: %d", taskContextBytes);
        c.b3Log("sensor: %d", sensorTaskContextBytes);
    }

    // Double buffered event arrays
    var eventBytes: c_int = 0;
    eventBytes += array.byteCount(&world.bodyMoveEvents);
    eventBytes += array.byteCount(&world.sensorBeginEvents);
    eventBytes += array.byteCount(&world.contactBeginEvents);
    eventBytes += array.byteCount(&world.sensorEndEvents[0]);
    eventBytes += array.byteCount(&world.sensorEndEvents[1]);
    eventBytes += array.byteCount(&world.contactEndEvents[0]);
    eventBytes += array.byteCount(&world.contactEndEvents[1]);
    eventBytes += array.byteCount(&world.contactHitEvents);
    eventBytes += array.byteCount(&world.jointEvents);
    total += widen(eventBytes);

    if (log) {
        c.b3Log("events: %d", eventBytes);
    }

    // Debug draw bit sets
    var debugBytes: c_int = 0;
    debugBytes += c.b3GetBitSetBytes(&world.debugBodySet);
    debugBytes += c.b3GetBitSetBytes(&world.debugJointSet);
    debugBytes += c.b3GetBitSetBytes(&world.debugContactSet);
    debugBytes += c.b3GetBitSetBytes(&world.debugIslandSet);
    total += widen(debugBytes);

    if (log) {
        c.b3Log("debug draw: %d", debugBytes);
    }

    // stack allocator
    total += widen(world.stack.capacity);

    if (log) {
        c.b3Log("stack allocator: %d", world.stack.capacity);
        c.b3Log("total: %u KB", @as(u32, @truncate(total / 1024)));
    }

    return total;
}

pub export fn b3World_DumpMemoryStats(worldId: c.b3WorldId) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    _ = getWorldByteCount(world, true);
}

pub export fn b3World_GetCounters(worldId: c.b3WorldId) c.b3Counters {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return .{};

    var s: c.b3Counters = .{};
    s.bodyCount = c.b3GetIdCount(&world.bodyIdPool);
    s.shapeCount = c.b3GetIdCount(&world.shapeIdPool);
    s.contactCount = c.b3GetIdCount(&world.contactIdPool);
    s.jointCount = c.b3GetIdCount(&world.jointIdPool);
    s.islandCount = c.b3GetIdCount(&world.islandIdPool);

    const staticTree = &world.broadPhase.trees[c.b3_staticBody];
    s.staticTreeHeight = c.b3DynamicTree_GetHeight(staticTree);

    const dynamicTree = &world.broadPhase.trees[c.b3_dynamicBody];
    const kinematicTree = &world.broadPhase.trees[c.b3_kinematicBody];
    s.treeHeight = c.b3MaxInt(c.b3DynamicTree_GetHeight(dynamicTree), c.b3DynamicTree_GetHeight(kinematicTree));

    s.satCallCount = world.satCallCount;
    s.satCacheHitCount = world.satCacheHitCount;
    s.manifoldCounts = world.manifoldCounts;
    s.stackUsed = world.stack.maxAllocation;
    s.byteCount = @bitCast(getWorldByteCount(world, false));
    s.taskCount = world.stepContext.*.taskCount;
    s.enqueueCount = world.stepContext.*.enqueueCount;

    comptime std.debug.assert(graph_color_count == @typeInfo(@FieldType(c.b3Counters, "colorCounts")).array.len);

    s.awakeContactCount = 0;
    for (&world.constraintGraph.colors, &s.colorCounts) |*color, *colorCount| {
        const colorContactCount = color.convexContacts.count + color.contacts.count;
        colorCount.* = colorContactCount + color.jointSims.count;
        s.awakeContactCount += colorContactCount;
    }
    s.awakeContactCount += c.b3GetSolverSet(world, c.b3_awakeSet).*.contactIndices.count;

    s.recycledContactCount = 0;
    s.arenaCapacity = 0;
    s.distanceIterations = 0;
    s.pushBackIterations = 0;
    s.rootIterations = 0;
    for (world.taskContexts.data[0..usz(world.workerCount)]) |*taskContext| {
        s.recycledContactCount += taskContext.recycledContactCount;

        s.distanceIterations = c.b3MaxInt(s.distanceIterations, taskContext.distanceIterations);
        s.pushBackIterations = c.b3MaxInt(s.pushBackIterations, taskContext.pushBackIterations);
        s.rootIterations = c.b3MaxInt(s.rootIterations, taskContext.rootIterations);

        const peak = taskContext.arena.shared.*.peakDemand;
        if (peak > s.arenaCapacity) {
            s.arenaCapacity = peak;
        }
    }

    return s;
}

const WorldQueryContext = struct {
    world: *c.b3World,
    fcn: ?*const c.b3OverlapResultFcn,
    filter: c.b3QueryFilter,
    userContext: ?*anyopaque,
};

fn treeQueryCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const shapeId = userDataId(userData);
    const worldContext: *WorldQueryContext = @ptrCast(@alignCast(context));
    const world = worldContext.world;

    const shape = array.get(&world.shapes, shapeId);

    const shapeFilter = shape.filter;
    const queryFilter = worldContext.filter;

    if (c.b3ShouldQueryCollide(&shapeFilter, &queryFilter) == false) {
        return true;
    }

    const id: c.b3ShapeId = .{ .index1 = shapeId + 1, .world0 = world.worldId, .generation = shape.generation };
    return worldContext.fcn.?(id, worldContext.userContext);
}

pub export fn b3World_OverlapAABB(worldId: c.b3WorldId, aabb: c.b3AABB, filter: c.b3QueryFilter, userFcn: ?*const c.b3OverlapResultFcn, userContext: ?*anyopaque) c.b3TreeStats {
    var treeStats: c.b3TreeStats = .{};

    if (!checkInput(c.b3IsValidAABB(aabb), "b3IsValidAABB( aabb )", @src())) return treeStats;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return treeStats;

    var fcn = userFcn;
    var context = userContext;
    var recWriter: c.b3RecQueryWriter = std.mem.zeroes(c.b3RecQueryWriter);
    if (world.recording != null) {
        c.b3RecQueryBegin(&recWriter, context, filter.id, filter.name);
        recWriter.userFcn.overlapFcn = fcn;
        c.b3RecW_WORLDID(&recWriter.buf, worldId);
        c.b3RecW_AABB(&recWriter.buf, aabb);
        c.b3RecW_QUERYFILTER(&recWriter.buf, filter);
        recWriter.countOffset = c.b3RecReserveU32(&recWriter.buf);
        fcn = &c.b3RecOverlapTrampoline;
        context = &recWriter;
    }

    var worldContext: WorldQueryContext = .{ .world = world, .fcn = fcn, .filter = filter, .userContext = context };

    for (&world.broadPhase.trees) |*tree| {
        const treeResult = c.b3DynamicTree_Query(tree, aabb, filter.maskBits, false, &treeQueryCallback, &worldContext);

        treeStats.nodeVisits += treeResult.nodeVisits;
        treeStats.leafVisits += treeResult.leafVisits;
    }

    if (world.recording != null) {
        c.b3RecPatchU32(&recWriter.buf, recWriter.countOffset, recWriter.hitCount);
        c.b3RecW_TREESTATS(&recWriter.buf, treeStats);
        c.b3RecQueryCommit(world.recording, c.b3_recOpQueryOverlapAABB, &recWriter);
    }

    return treeStats;
}

pub export fn b3World_OverlapAABB_Static(worldId: c.b3WorldId, aabb: c.b3AABB, filter: c.b3QueryFilter, fcn: ?*const c.b3OverlapResultFcn, context: ?*anyopaque) c.b3TreeStats {
    if (!checkInput(c.b3IsValidAABB(aabb), "b3IsValidAABB( aabb )", @src())) return .{};

    const world = b3GetWorldFromId(worldId);

    var worldContext: WorldQueryContext = .{ .world = world, .fcn = fcn, .filter = filter, .userContext = context };
    return c.b3DynamicTree_QueryRelaxed(&world.broadPhase.trees[c.b3_staticBody], aabb, filter.maskBits, false, &treeQueryCallback, &worldContext);
}

const WorldOverlapContext = struct {
    world: *c.b3World,
    fcn: ?*const c.b3OverlapResultFcn,
    filter: c.b3QueryFilter,
    proxy: c.b3ShapeProxy,
    origin: c.b3Pos,
    userContext: ?*anyopaque,
};

fn treeOverlapCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const shapeId = userDataId(userData);
    const worldContext: *WorldOverlapContext = @ptrCast(@alignCast(context));
    const world = worldContext.world;

    const shape = array.get(&world.shapes, shapeId);

    const shapeFilter = shape.filter;
    const queryFilter = worldContext.filter;

    if (c.b3ShouldQueryCollide(&shapeFilter, &queryFilter) == false) {
        return true;
    }

    // Re-center on the query origin so the overlap test stays in float precision far from the origin
    const body = array.get(&world.bodies, shape.bodyId);
    const transform = c.b3ToRelativeTransform(c.b3GetBodyTransformQuick(world, body), worldContext.origin);

    const overlapping = c.b3OverlapShape(shape, transform, &worldContext.proxy);
    if (overlapping == false) {
        return true;
    }

    const id: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = world.worldId, .generation = shape.generation };
    return worldContext.fcn.?(id, worldContext.userContext);
}

pub export fn b3World_OverlapShape(worldId: c.b3WorldId, origin: c.b3Pos, proxy: *const c.b3ShapeProxy, filter: c.b3QueryFilter, userFcn: ?*const c.b3OverlapResultFcn, userContext: ?*anyopaque) c.b3TreeStats {
    var treeStats: c.b3TreeStats = .{};

    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return treeStats;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return treeStats;

    var fcn = userFcn;
    var context = userContext;
    var recWriter: c.b3RecQueryWriter = std.mem.zeroes(c.b3RecQueryWriter);
    if (world.recording != null) {
        c.b3RecQueryBegin(&recWriter, context, filter.id, filter.name);
        recWriter.userFcn.overlapFcn = fcn;
        c.b3RecW_WORLDID(&recWriter.buf, worldId);
        c.b3RecW_POSITION(&recWriter.buf, origin);
        c.b3RecW_SHAPEPROXY(&recWriter.buf, proxy.*);
        c.b3RecW_QUERYFILTER(&recWriter.buf, filter);
        recWriter.countOffset = c.b3RecReserveU32(&recWriter.buf);
        fcn = &c.b3RecOverlapTrampoline;
        context = &recWriter;
    }

    // Bound the proxy in origin relative space then lift to a conservative world float box
    const aabb = c.b3OffsetAABB(c.b3MakeAABB(proxy.points, proxy.count, proxy.radius), origin);
    var worldContext: WorldOverlapContext = .{
        .world = world,
        .fcn = fcn,
        .filter = filter,
        .proxy = proxy.*,
        .origin = origin,
        .userContext = context,
    };

    for (&world.broadPhase.trees) |*tree| {
        const treeResult = c.b3DynamicTree_Query(tree, aabb, filter.maskBits, false, &treeOverlapCallback, &worldContext);

        treeStats.nodeVisits += treeResult.nodeVisits;
        treeStats.leafVisits += treeResult.leafVisits;
    }

    if (world.recording != null) {
        c.b3RecPatchU32(&recWriter.buf, recWriter.countOffset, recWriter.hitCount);
        c.b3RecW_TREESTATS(&recWriter.buf, treeStats);
        c.b3RecQueryCommit(world.recording, c.b3_recOpQueryOverlapShape, &recWriter);
    }

    return treeStats;
}

pub export fn b3World_OverlapShape_Static(worldId: c.b3WorldId, origin: c.b3Pos, proxy: *const c.b3ShapeProxy, filter: c.b3QueryFilter, fcn: ?*const c.b3OverlapResultFcn, context: ?*anyopaque) c.b3TreeStats {
    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return .{};

    const world = b3GetWorldFromId(worldId);

    const aabb = c.b3OffsetAABB(c.b3MakeAABB(proxy.points, proxy.count, proxy.radius), origin);
    var worldContext: WorldOverlapContext = .{
        .world = world,
        .fcn = fcn,
        .filter = filter,
        .proxy = proxy.*,
        .origin = origin,
        .userContext = context,
    };

    return c.b3DynamicTree_QueryRelaxed(&world.broadPhase.trees[c.b3_staticBody], aabb, filter.maskBits, false, &treeOverlapCallback, &worldContext);
}

const WorldMoverContext = struct {
    world: *c.b3World,
    fcn: ?*const c.b3PlaneResultFcn,
    filter: c.b3QueryFilter,
    mover: c.b3Capsule,
    origin: c.b3Pos,
    userContext: ?*anyopaque,
};

fn treeCollideCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const shapeId = userDataId(userData);
    const worldContext: *WorldMoverContext = @ptrCast(@alignCast(context));
    const world = worldContext.world;

    const shape = array.get(&world.shapes, shapeId);

    const shapeFilter = shape.filter;
    const queryFilter = worldContext.filter;

    if (c.b3ShouldQueryCollide(&shapeFilter, &queryFilter) == false) {
        return true;
    }

    // Re-center on the query origin, the mover and the resulting planes are origin relative
    const body = array.get(&world.bodies, shape.bodyId);
    const bodyTransform = c.b3GetBodyTransformQuick(world, body);
    const transform = c.b3ToRelativeTransform(bodyTransform, worldContext.origin);

    var buffer: [64]c.b3PlaneResult = undefined;
    const count = c.b3CollideMover(&buffer, buffer.len, shape, transform, &worldContext.mover);

    if (count > 0) {
        const id: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = world.worldId, .generation = shape.generation };
        return worldContext.fcn.?(id, &buffer, count, worldContext.userContext);
    }

    return true;
}

// It is tempting to use a shape proxy for the mover, but this makes handling deep overlap difficult and the generality may
// not be worth it.
pub export fn b3World_CollideMover(worldId: c.b3WorldId, origin: c.b3Pos, mover: *const c.b3Capsule, filter: c.b3QueryFilter, userFcn: ?*const c.b3PlaneResultFcn, userContext: ?*anyopaque) void {
    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    var fcn = userFcn;
    var context = userContext;
    var recWriter: c.b3RecQueryWriter = std.mem.zeroes(c.b3RecQueryWriter);
    if (world.recording != null) {
        c.b3RecQueryBegin(&recWriter, context, filter.id, filter.name);
        recWriter.userFcn.planeFcn = fcn;
        c.b3RecW_WORLDID(&recWriter.buf, worldId);
        c.b3RecW_POSITION(&recWriter.buf, origin);
        c.b3RecW_CAPSULE(&recWriter.buf, mover.*);
        c.b3RecW_QUERYFILTER(&recWriter.buf, filter);
        recWriter.countOffset = c.b3RecReserveU32(&recWriter.buf);
        fcn = &c.b3RecPlaneTrampoline;
        context = &recWriter;
    }

    const r: c.b3Vec3 = .{ .x = mover.radius, .y = mover.radius, .z = mover.radius };

    var relBox: c.b3AABB = undefined;
    relBox.lowerBound = c.b3Sub(c.b3Min(mover.center1, mover.center2), r);
    relBox.upperBound = c.b3Add(c.b3Max(mover.center1, mover.center2), r);
    const aabb = c.b3OffsetAABB(relBox, origin);

    var worldContext: WorldMoverContext = .{
        .world = world,
        .fcn = fcn,
        .filter = filter,
        .mover = mover.*,
        .origin = origin,
        .userContext = context,
    };

    for (&world.broadPhase.trees) |*tree| {
        _ = c.b3DynamicTree_Query(tree, aabb, filter.maskBits, false, &treeCollideCallback, &worldContext);
    }

    if (world.recording != null) {
        c.b3RecPatchU32(&recWriter.buf, recWriter.countOffset, recWriter.hitCount);
        c.b3RecQueryCommit(world.recording, c.b3_recOpQueryCollideMover, &recWriter);
    }
}

const WorldRayCastContext = struct {
    world: *c.b3World,
    fcn: ?*const c.b3CastResultFcn,
    filter: c.b3QueryFilter,
    fraction: f32,
    origin: c.b3Pos,
    userContext: ?*anyopaque,
};

fn rayCastCallback(input: [*c]const c.b3RayCastInput, proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) f32 {
    _ = proxyId;

    const shapeId = userDataId(userData);
    const worldContext: *WorldRayCastContext = @ptrCast(@alignCast(context));
    const world = worldContext.world;

    const shape = array.get(&world.shapes, shapeId);
    const shapeFilter = shape.filter;
    const queryFilter = worldContext.filter;

    if (c.b3ShouldQueryCollide(&shapeFilter, &queryFilter) == false) {
        return input.*.maxFraction;
    }

    const body = array.get(&world.bodies, shape.bodyId);
    const bodyTransform = c.b3GetBodyTransformQuick(world, body);
    const transform = c.b3ToRelativeTransform(bodyTransform, worldContext.origin);

    var localInput = input.*;
    localInput.origin = c.b3Vec3_zero;
    const output = c.b3RayCastShape(shape, transform, &localInput);

    if (output.hit) {
        base.assert(output.fraction <= input.*.maxFraction);

        const id: c.b3ShapeId = .{ .index1 = shapeId + 1, .world0 = world.worldId, .generation = shape.generation };
        const point = c.b3OffsetPos(worldContext.origin, output.point);
        const materialIndex = c.b3ClampInt(output.materialIndex, 0, shape.materialCount - 1);
        const userMaterialId = shapeMaterials(shape)[usz(materialIndex)].userMaterialId;

        const triangleIndex = output.triangleIndex;
        const childIndex = output.childIndex;
        const fraction = worldContext.fcn.?(id, point, output.normal, output.fraction, userMaterialId, triangleIndex, childIndex, worldContext.userContext);

        // The user may return -1 to skip this shape
        if (0.0 <= fraction and fraction <= 1.0) {
            worldContext.fraction = fraction;
        }

        return fraction;
    }

    return input.*.maxFraction;
}

pub export fn b3World_CastRay(worldId: c.b3WorldId, origin: c.b3Pos, translation: c.b3Vec3, filter: c.b3QueryFilter, userFcn: ?*const c.b3CastResultFcn, userContext: ?*anyopaque) c.b3TreeStats {
    var treeStats: c.b3TreeStats = .{};

    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return treeStats;
    if (!checkInput(c.b3IsValidVec3(translation), "b3IsValidVec3( translation )", @src())) return treeStats;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return treeStats;

    var fcn = userFcn;
    var context = userContext;
    var recWriter: c.b3RecQueryWriter = std.mem.zeroes(c.b3RecQueryWriter);
    if (world.recording != null) {
        c.b3RecQueryBegin(&recWriter, context, filter.id, filter.name);
        recWriter.userFcn.castFcn = fcn;
        c.b3RecW_WORLDID(&recWriter.buf, worldId);
        c.b3RecW_POSITION(&recWriter.buf, origin);
        c.b3RecW_VEC3(&recWriter.buf, translation);
        c.b3RecW_QUERYFILTER(&recWriter.buf, filter);
        recWriter.countOffset = c.b3RecReserveU32(&recWriter.buf);
        fcn = &c.b3RecCastTrampoline;
        context = &recWriter;
    }

    // The tree traverses in float relative to the world origin. Each shape is then re-differenced at
    // full precision against the origin, so a hit stays accurate far from the origin.
    var input: c.b3RayCastInput = .{ .origin = c.b3ToVec3(origin), .translation = translation, .maxFraction = 1.0 };

    var worldContext: WorldRayCastContext = .{ .world = world, .fcn = fcn, .filter = filter, .fraction = 1.0, .origin = origin, .userContext = context };

    for (&world.broadPhase.trees) |*tree| {
        const treeResult = c.b3DynamicTree_RayCast(tree, &input, filter.maskBits, false, &rayCastCallback, &worldContext);
        treeStats.nodeVisits += treeResult.nodeVisits;
        treeStats.leafVisits += treeResult.leafVisits;

        if (worldContext.fraction == 0.0) {
            break;
        }

        input.maxFraction = worldContext.fraction;
    }

    if (world.recording != null) {
        c.b3RecPatchU32(&recWriter.buf, recWriter.countOffset, recWriter.hitCount);
        c.b3RecW_TREESTATS(&recWriter.buf, treeStats);
        c.b3RecQueryCommit(world.recording, c.b3_recOpQueryCastRay, &recWriter);
    }

    return treeStats;
}

pub export fn b3World_CastRay_Static(worldId: c.b3WorldId, origin: c.b3Pos, translation: c.b3Vec3, filter: c.b3QueryFilter, fcn: ?*const c.b3CastResultFcn, context: ?*anyopaque) c.b3TreeStats {
    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return .{};
    if (!checkInput(c.b3IsValidVec3(translation), "b3IsValidVec3( translation )", @src())) return .{};

    const world = b3GetWorldFromId(worldId);

    const input: c.b3RayCastInput = .{ .origin = c.b3ToVec3(origin), .translation = translation, .maxFraction = 1.0 };
    var worldContext: WorldRayCastContext = .{ .world = world, .fcn = fcn, .filter = filter, .fraction = 1.0, .origin = origin, .userContext = context };

    return c.b3DynamicTree_RayCastRelaxed(&world.broadPhase.trees[c.b3_staticBody], &input, filter.maskBits, false, &rayCastCallback, &worldContext);
}

// This callback finds the closest hit. This is the most common callback used in games.
fn rayCastClosestFcn(shapeId: c.b3ShapeId, point: c.b3Pos, normal: c.b3Vec3, fraction: f32, userMaterialId: u64, triangleIndex: c_int, childIndex: c_int, context: ?*anyopaque) callconv(.c) f32 {
    // Ignore initial overlap
    if (fraction == 0.0) {
        return -1.0;
    }

    const rayResult: *c.b3RayResult = @ptrCast(@alignCast(context));
    rayResult.shapeId = shapeId;
    rayResult.point = point;
    rayResult.normal = normal;
    rayResult.fraction = fraction;
    rayResult.userMaterialId = userMaterialId;
    rayResult.triangleIndex = triangleIndex;
    rayResult.childIndex = childIndex;
    rayResult.hit = true;
    return fraction;
}

pub export fn b3World_CastRayClosest(worldId: c.b3WorldId, origin: c.b3Pos, translation: c.b3Vec3, filter: c.b3QueryFilter) c.b3RayResult {
    var result: c.b3RayResult = .{};

    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return result;
    if (!checkInput(c.b3IsValidVec3(translation), "b3IsValidVec3( translation )", @src())) return result;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return result;

    // The tree traverses in float relative to the world origin. Each shape is then re-differenced at
    // full precision against its body, so a hit stays accurate far from the origin.
    var input: c.b3RayCastInput = .{ .origin = c.b3ToVec3(origin), .translation = translation, .maxFraction = 1.0 };
    var worldContext: WorldRayCastContext = .{
        .world = world,
        .fcn = &rayCastClosestFcn,
        .filter = filter,
        .fraction = 1.0,
        .origin = origin,
        .userContext = &result,
    };

    for (&world.broadPhase.trees) |*tree| {
        const treeResult = c.b3DynamicTree_RayCast(tree, &input, filter.maskBits, false, &rayCastCallback, &worldContext);
        result.nodeVisits += treeResult.nodeVisits;
        result.leafVisits += treeResult.leafVisits;

        if (worldContext.fraction == 0.0) {
            break;
        }

        input.maxFraction = worldContext.fraction;
    }

    // Closed query, no user callback: record the inputs and the single result for the replay compare.
    if (world.recording != null) {
        var recWriter: c.b3RecQueryWriter = std.mem.zeroes(c.b3RecQueryWriter);
        c.b3RecQueryBegin(&recWriter, null, filter.id, filter.name);
        c.b3RecW_WORLDID(&recWriter.buf, worldId);
        c.b3RecW_POSITION(&recWriter.buf, origin);
        c.b3RecW_VEC3(&recWriter.buf, translation);
        c.b3RecW_QUERYFILTER(&recWriter.buf, filter);
        c.b3RecW_RAYRESULT(&recWriter.buf, result);
        c.b3RecQueryCommit(world.recording, c.b3_recOpQueryCastRayClosest, &recWriter);
    }

    return result;
}

const WorldShapeCastContext = struct {
    world: *c.b3World,
    fcn: ?*const c.b3CastResultFcn,
    filter: c.b3QueryFilter,
    fraction: f32,
    origin: c.b3Pos,
    // origin relative input
    input: c.b3ShapeCastInput,
    userContext: ?*anyopaque,
};

fn shapeCastCallback(input: [*c]const c.b3BoxCastInput, proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) f32 {
    _ = proxyId;

    const shapeId = userDataId(userData);
    const worldContext: *WorldShapeCastContext = @ptrCast(@alignCast(context));
    const world = worldContext.world;

    const shape = array.get(&world.shapes, shapeId);
    const shapeFilter = shape.filter;
    const queryFilter = worldContext.filter;

    if (c.b3ShouldQueryCollide(&shapeFilter, &queryFilter) == false) {
        return input.*.maxFraction;
    }

    // Rebuild from the origin relative input, taking only the advancing fraction from the tree.
    // The tree box is world float and would lose the cast far from the origin.
    var localInput = worldContext.input;
    localInput.maxFraction = input.*.maxFraction;

    // Re-center on the query origin so the per-shape cast stays in float precision far from the origin
    const body = array.get(&world.bodies, shape.bodyId);
    const transform = c.b3ToRelativeTransform(c.b3GetBodyTransformQuick(world, body), worldContext.origin);

    const output = c.b3ShapeCastShape(shape, transform, &localInput);

    if (output.hit) {
        const id: c.b3ShapeId = .{ .index1 = shapeId + 1, .world0 = world.worldId, .generation = shape.generation };
        const materialIndex = c.b3ClampInt(output.materialIndex, 0, shape.materialCount - 1);
        const userMaterialId = shapeMaterials(shape)[usz(materialIndex)].userMaterialId;

        const triangleIndex = output.triangleIndex;
        const childIndex = output.childIndex;
        const fraction = worldContext.fcn.?(id, c.b3OffsetPos(worldContext.origin, output.point), output.normal, output.fraction, userMaterialId, triangleIndex, childIndex, worldContext.userContext);

        // The user may return -1 to skip this shape
        if (0.0 <= fraction and fraction <= 1.0) {
            worldContext.fraction = fraction;
        }

        return fraction;
    }

    return input.*.maxFraction;
}

fn makeShapeCastContext(world: *c.b3World, fcn: ?*const c.b3CastResultFcn, filter: c.b3QueryFilter, origin: c.b3Pos, proxy: *const c.b3ShapeProxy, translation: c.b3Vec3, context: ?*anyopaque) WorldShapeCastContext {
    var worldContext: WorldShapeCastContext = .{
        .world = world,
        .fcn = fcn,
        .filter = filter,
        .fraction = 1.0,
        .origin = origin,
        .input = std.mem.zeroes(c.b3ShapeCastInput),
        .userContext = context,
    };
    worldContext.input.proxy = proxy.*;
    worldContext.input.translation = translation;
    worldContext.input.maxFraction = 1.0;
    worldContext.input.canEncroach = false;
    return worldContext;
}

pub export fn b3World_CastShape(worldId: c.b3WorldId, origin: c.b3Pos, proxy: *const c.b3ShapeProxy, translation: c.b3Vec3, filter: c.b3QueryFilter, userFcn: ?*const c.b3CastResultFcn, userContext: ?*anyopaque) c.b3TreeStats {
    var treeStats: c.b3TreeStats = .{};

    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return treeStats;
    if (!checkInput(c.b3IsValidVec3(translation), "b3IsValidVec3( translation )", @src())) return treeStats;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return treeStats;

    var fcn = userFcn;
    var context = userContext;
    var recWriter: c.b3RecQueryWriter = std.mem.zeroes(c.b3RecQueryWriter);
    if (world.recording != null) {
        c.b3RecQueryBegin(&recWriter, context, filter.id, filter.name);
        recWriter.userFcn.castFcn = fcn;
        c.b3RecW_WORLDID(&recWriter.buf, worldId);
        c.b3RecW_POSITION(&recWriter.buf, origin);
        c.b3RecW_SHAPEPROXY(&recWriter.buf, proxy.*);
        c.b3RecW_VEC3(&recWriter.buf, translation);
        c.b3RecW_QUERYFILTER(&recWriter.buf, filter);
        recWriter.countOffset = c.b3RecReserveU32(&recWriter.buf);
        fcn = &c.b3RecCastTrampoline;
        context = &recWriter;
    }

    var worldContext = makeShapeCastContext(world, fcn, filter, origin, proxy, translation, context);

    // Bound the proxy in origin relative space then lift to a conservative world float box. The tree
    // node boxes use the same directed rounding, so the swept box never clips a shape far from the
    // origin. Per shape casts re-difference at full precision against the carried origin.
    const localBox = c.b3MakeAABB(proxy.points, proxy.count, proxy.radius);
    var treeInput: c.b3BoxCastInput = .{ .box = c.b3OffsetAABB(localBox, origin), .translation = translation, .maxFraction = 1.0 };

    for (&world.broadPhase.trees) |*tree| {
        const treeResult = c.b3DynamicTree_BoxCast(tree, &treeInput, filter.maskBits, false, &shapeCastCallback, &worldContext);
        treeStats.nodeVisits += treeResult.nodeVisits;
        treeStats.leafVisits += treeResult.leafVisits;

        if (worldContext.fraction == 0.0) {
            break;
        }

        treeInput.maxFraction = worldContext.fraction;
    }

    if (world.recording != null) {
        c.b3RecPatchU32(&recWriter.buf, recWriter.countOffset, recWriter.hitCount);
        c.b3RecW_TREESTATS(&recWriter.buf, treeStats);
        c.b3RecQueryCommit(world.recording, c.b3_recOpQueryCastShape, &recWriter);
    }

    return treeStats;
}

pub export fn b3World_CastShape_Static(worldId: c.b3WorldId, origin: c.b3Pos, proxy: *const c.b3ShapeProxy, translation: c.b3Vec3, filter: c.b3QueryFilter, fcn: ?*const c.b3CastResultFcn, context: ?*anyopaque) c.b3TreeStats {
    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return .{};
    if (!checkInput(c.b3IsValidVec3(translation), "b3IsValidVec3( translation )", @src())) return .{};

    const world = b3GetWorldFromId(worldId);

    var worldContext = makeShapeCastContext(world, fcn, filter, origin, proxy, translation, context);

    const localBox = c.b3MakeAABB(proxy.points, proxy.count, proxy.radius);
    const treeInput: c.b3BoxCastInput = .{ .box = c.b3OffsetAABB(localBox, origin), .translation = translation, .maxFraction = 1.0 };

    return c.b3DynamicTree_BoxCastRelaxed(&world.broadPhase.trees[c.b3_staticBody], &treeInput, filter.maskBits, false, &shapeCastCallback, &worldContext);
}

const WorldMoverCastContext = struct {
    world: *c.b3World,
    fcn: ?*const c.b3MoverFilterFcn,
    filter: c.b3QueryFilter,
    fraction: f32,
    origin: c.b3Pos,
    // origin relative input
    input: c.b3ShapeCastInput,
    userContext: ?*anyopaque,
};

fn moverCastCallback(input: [*c]const c.b3BoxCastInput, proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) f32 {
    _ = proxyId;

    const shapeId = userDataId(userData);
    const worldContext: *WorldMoverCastContext = @ptrCast(@alignCast(context));
    const world = worldContext.world;

    const shape = array.get(&world.shapes, shapeId);
    const shapeFilter = shape.filter;
    const queryFilter = worldContext.filter;

    if (c.b3ShouldQueryCollide(&shapeFilter, &queryFilter) == false) {
        return worldContext.fraction;
    }

    if (worldContext.fcn) |fcn| {
        const id: c.b3ShapeId = .{ .index1 = shapeId + 1, .world0 = world.worldId, .generation = shape.generation };
        const shouldCollide = fcn(id, worldContext.userContext);
        if (shouldCollide == false) {
            return worldContext.fraction;
        }
    }

    // Rebuild from the origin relative input, taking only the advancing fraction from the tree
    var localInput = worldContext.input;
    localInput.maxFraction = input.*.maxFraction;

    // Re-center on the query origin so the per-shape cast stays in float precision far from the origin
    const body = array.get(&world.bodies, shape.bodyId);
    const transform = c.b3ToRelativeTransform(c.b3GetBodyTransformQuick(world, body), worldContext.origin);

    const output = c.b3ShapeCastShape(shape, transform, &localInput);
    if (output.fraction == 0.0) {
        // Ignore overlapping shapes
        return worldContext.fraction;
    }

    worldContext.fraction = output.fraction;
    return output.fraction;
}

pub export fn b3World_CastMover(worldId: c.b3WorldId, origin: c.b3Pos, mover: *const c.b3Capsule, translation: c.b3Vec3, filter: c.b3QueryFilter, userFcn: ?*const c.b3MoverFilterFcn, userContext: ?*anyopaque) f32 {
    if (!checkInput(c.b3IsValidPosition(origin), "b3IsValidPosition( origin )", @src())) return 1.0;
    if (!checkInput(c.b3IsValidVec3(translation), "b3IsValidVec3( translation )", @src())) return 1.0;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return 1.0;

    // The mover filter is a per-shape bool(shapeId, ctx) decision, the same shape as an overlap
    // callback, so the overlap trampoline captures it. Installing it even when the user passed no
    // filter records an accept-all stream that replays identically.
    var fcn = userFcn;
    var context = userContext;
    var recWriter: c.b3RecQueryWriter = std.mem.zeroes(c.b3RecQueryWriter);
    if (world.recording != null) {
        c.b3RecQueryBegin(&recWriter, context, filter.id, filter.name);
        recWriter.userFcn.moverFilterFcn = fcn;
        c.b3RecW_WORLDID(&recWriter.buf, worldId);
        c.b3RecW_POSITION(&recWriter.buf, origin);
        c.b3RecW_CAPSULE(&recWriter.buf, mover.*);
        c.b3RecW_VEC3(&recWriter.buf, translation);
        c.b3RecW_QUERYFILTER(&recWriter.buf, filter);
        recWriter.countOffset = c.b3RecReserveU32(&recWriter.buf);
        fcn = &c.b3RecOverlapTrampoline;
        context = &recWriter;
    }

    var worldContext: WorldMoverCastContext = .{
        .world = world,
        .fcn = fcn,
        .filter = filter,
        .fraction = 1.0,
        .origin = origin,
        .input = std.mem.zeroes(c.b3ShapeCastInput),
        .userContext = context,
    };
    worldContext.input.proxy = .{ .points = &mover.center1, .count = 2, .radius = mover.radius };
    worldContext.input.translation = translation;
    worldContext.input.maxFraction = 1.0;
    worldContext.input.canEncroach = mover.radius > 0.0;

    // Bound the capsule in origin relative space then lift to a conservative world float box
    const centers = [2]c.b3Vec3{ mover.center1, mover.center2 };
    var treeInput: c.b3BoxCastInput = .{ .box = c.b3OffsetAABB(c.b3MakeAABB(&centers, 2, mover.radius), origin), .translation = translation, .maxFraction = 1.0 };

    for (&world.broadPhase.trees) |*tree| {
        _ = c.b3DynamicTree_BoxCast(tree, &treeInput, filter.maskBits, false, &moverCastCallback, &worldContext);

        if (worldContext.fraction == 0.0) {
            break;
        }

        treeInput.maxFraction = worldContext.fraction;
    }

    if (world.recording != null) {
        // The mover filter type aliases the overlap trampoline, so the user fcn lands in the same
        // union slot. Backpatch the accept count, then record the returned fraction as the tail.
        c.b3RecPatchU32(&recWriter.buf, recWriter.countOffset, recWriter.hitCount);
        c.b3RecW_F32(&recWriter.buf, worldContext.fraction);
        c.b3RecQueryCommit(world.recording, c.b3_recOpQueryCastMover, &recWriter);
    }

    return worldContext.fraction;
}

pub export fn b3World_SetCustomFilterCallback(worldId: c.b3WorldId, fcn: ?*const c.b3CustomFilterFcn, context: ?*anyopaque) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;
    world.customFilterFcn = fcn;
    world.customFilterContext = context;
}

pub export fn b3World_SetPreSolveCallback(worldId: c.b3WorldId, fcn: ?*const c.b3PreSolveFcn, context: ?*anyopaque) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;
    world.preSolveFcn = fcn;
    world.preSolveContext = context;
}

pub export fn b3World_SetGravity(worldId: c.b3WorldId, gravity: c.b3Vec3) void {
    if (!checkInput(c.b3IsValidVec3(gravity), "b3IsValidVec3( gravity )", @src())) return;

    const world = b3GetWorldFromId(worldId);

    rec(world, "WorldSetGravity", .{ .world = worldId, .gravity = gravity });

    world.gravity = gravity;
}

pub export fn b3World_GetGravity(worldId: c.b3WorldId) c.b3Vec3 {
    return b3GetWorldFromId(worldId).gravity;
}

const ExplosionContext = struct {
    world: *c.b3World,
    position: c.b3Pos,
    radius: f32,
    falloff: f32,
    impulsePerArea: f32,
};

fn explosionCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const shapeId = userDataId(userData);
    const explosionContext: *ExplosionContext = @ptrCast(@alignCast(context));
    const world = explosionContext.world;

    const shape = array.get(&world.shapes, shapeId);
    if (shape.explosionScale == 0.0) {
        return true;
    }

    const body = array.get(&world.bodies, shape.bodyId);
    base.assert(body.type == c.b3_dynamicBody);

    const xf = c.b3GetBodyTransformQuick(world, body);

    // Re-center the explosion into the shape local frame so distance and direction stay precise
    // far from the origin. Everything below runs in that near-origin frame.
    var localPosition = c.b3InvTransformWorldPoint(xf, explosionContext.position);

    var input: c.b3DistanceInput = undefined;
    input.proxyA = c.b3MakeShapeProxy(shape);
    input.proxyB = .{ .points = &localPosition, .count = 1, .radius = 0.0 };
    input.transform = c.b3Transform_identity;
    input.useRadii = true;

    var cache: c.b3SimplexCache = .{};
    const output = c.b3ShapeDistance(&input, &cache, null, 0);

    const radius = explosionContext.radius;
    const falloff = explosionContext.falloff;
    if (output.distance > radius + falloff) {
        return true;
    }

    _ = c.b3WakeBody(world, body);

    if (body.setIndex != c.b3_awakeSet) {
        return true;
    }

    // Witness point is already in the body local query frame
    var closestPoint = output.pointA;
    if (output.distance == 0.0) {
        closestPoint = c.b3GetShapeCentroid(shape);
    }

    var direction = c.b3Sub(closestPoint, localPosition);
    if (c.b3LengthSquared(direction) > 100.0 * flt_epsilon * flt_epsilon) {
        direction = c.b3Normalize(direction);
    } else {
        direction = .{ .x = 1.0, .y = 0.0, .z = 0.0 };
    }

    const area = c.b3GetShapeProjectedArea(shape, direction);
    var scale: f32 = 1.0;
    if (output.distance > radius and falloff > 0.0) {
        scale = c.b3ClampFloat((radius + falloff - output.distance) / falloff, 0.0, 1.0);
    }

    const magnitude = explosionContext.impulsePerArea * area * scale * shape.explosionScale;
    const impulse = c.b3MulSV(magnitude, c.b3RotateVector(xf.q, direction));

    const localIndex = body.localIndex;
    const set = c.b3GetSolverSet(world, c.b3_awakeSet);
    const state = array.get(&set.*.bodyStates, localIndex);
    const bodySim = array.get(&set.*.bodySims, localIndex);
    state.linearVelocity = c.b3MulAdd(state.linearVelocity, bodySim.invMass, impulse);

    // Lever arm from the center of mass to the closest point, rotated to world
    const r = c.b3RotateVector(xf.q, c.b3Sub(closestPoint, bodySim.localCenter));
    state.angularVelocity = c.b3Add(state.angularVelocity, c.b3MulMV(bodySim.invInertiaWorld, c.b3Cross(r, impulse)));

    return true;
}

pub export fn b3World_Explode(worldId: c.b3WorldId, explosionDef: *const c.b3ExplosionDef) void {
    const maskBits = explosionDef.maskBits;
    const position = explosionDef.position;
    const radius = explosionDef.radius;
    const falloff = explosionDef.falloff;
    const impulsePerArea = explosionDef.impulsePerArea;

    if (!checkInput(c.b3IsValidPosition(position), "b3IsValidPosition( position )", @src())) return;
    if (!checkInput(c.b3IsValidFloat(radius) and radius >= 0.0, "b3IsValidFloat( radius ) && radius >= 0.0f", @src())) return;
    if (!checkInput(c.b3IsValidFloat(falloff) and falloff >= 0.0, "b3IsValidFloat( falloff ) && falloff >= 0.0f", @src())) return;
    if (!checkInput(c.b3IsValidFloat(impulsePerArea), "b3IsValidFloat( impulsePerArea )", @src())) return;

    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldExplode", .{ .world = worldId, .def = explosionDef.* });

    // Locked due to waking
    world.locked = true;

    var explosionContext: ExplosionContext = .{ .world = world, .position = position, .radius = radius, .falloff = falloff, .impulsePerArea = impulsePerArea };

    // The broad-phase tree is float, so translate a local query box out to world with outward rounding
    const extent = radius + falloff;
    const localBox: c.b3AABB = .{
        .lowerBound = .{ .x = -extent, .y = -extent, .z = -extent },
        .upperBound = .{ .x = extent, .y = extent, .z = extent },
    };
    const aabb = c.b3OffsetAABB(localBox, position);

    _ = c.b3DynamicTree_Query(&world.broadPhase.trees[c.b3_dynamicBody], aabb, maskBits, false, &explosionCallback, &explosionContext);

    world.locked = false;
}

pub export fn b3World_RebuildStaticTree(worldId: c.b3WorldId) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldRebuildStaticTree", .{ .world = worldId });

    const staticTree = &world.broadPhase.trees[c.b3_staticBody];
    _ = c.b3DynamicTree_Rebuild(staticTree, true);
}

pub export fn b3World_EnableSpeculative(worldId: c.b3WorldId, flag: bool) void {
    const world = b3GetUnlockedWorldFromId(worldId) orelse return;

    rec(world, "WorldEnableSpeculative", .{ .world = worldId, .flag = flag });

    world.enableSpeculative = flag;
}

// The validators compile to empty functions unless B3_ENABLE_VALIDATION is set, as in the C.
const validation = c.B3_ENABLE_VALIDATION != 0;

/// This validates island graph connectivity for each body
pub export fn b3ValidateConnectivity(world: *c.b3World) void {
    if (!validation) return;

    for (items(&world.bodies), 0..) |*body, i| {
        const bodyIndex: c_int = @intCast(i);
        if (body.id == c.B3_NULL_INDEX) {
            c.b3ValidateFreeId(&world.bodyIdPool, bodyIndex);
            continue;
        }

        base.assert(bodyIndex == body.id);

        // Need to get the root island because islands are not merged until the next time step
        const bodyIslandId = body.islandId;
        const bodySetIndex = body.setIndex;

        var contactKey = body.headContactKey;
        while (contactKey != c.B3_NULL_INDEX) {
            const contactId = contactKey >> 1;
            const edgeIndex = contactKey & 1;

            const contact = array.get(&world.contacts, contactId);

            const touching = (contact.flags & contactTouchingFlag) != 0;
            if (touching) {
                if (bodySetIndex != c.b3_staticSet) {
                    const contactIslandId = contact.islandId;
                    base.assert(contactIslandId == bodyIslandId);
                }
            } else {
                base.assert(contact.islandId == c.B3_NULL_INDEX);
            }

            contactKey = contact.edges[usz(edgeIndex)].nextKey;
        }

        var jointKey = body.headJointKey;
        while (jointKey != c.B3_NULL_INDEX) {
            const jointId = jointKey >> 1;
            const edgeIndex = jointKey & 1;

            const joint = array.get(&world.joints, jointId);

            const otherEdgeIndex = edgeIndex ^ 1;

            const otherBody = array.get(&world.bodies, joint.edges[usz(otherEdgeIndex)].bodyId);

            if (bodySetIndex == c.b3_disabledSet or otherBody.setIndex == c.b3_disabledSet) {
                base.assert(joint.islandId == c.B3_NULL_INDEX);
            } else if (bodySetIndex == c.b3_staticSet) {
                // Intentional nesting
                if (otherBody.setIndex == c.b3_staticSet) {
                    base.assert(joint.islandId == c.B3_NULL_INDEX);
                }
            } else if (body.type != c.b3_dynamicBody and otherBody.type != c.b3_dynamicBody) {
                base.assert(joint.islandId == c.B3_NULL_INDEX);
            } else {
                const jointIslandId = joint.islandId;
                base.assert(jointIslandId == bodyIslandId);
            }

            jointKey = joint.edges[usz(edgeIndex)].nextKey;
        }
    }
}

/// Validates solver sets, but not island connectivity
pub export fn b3ValidateSolverSets(world: *c.b3World) void {
    if (!validation) return;

    base.assert(c.b3GetIdCapacity(&world.bodyIdPool) == world.bodies.count);
    base.assert(c.b3GetIdCapacity(&world.contactIdPool) == world.contacts.count);
    base.assert(c.b3GetIdCapacity(&world.jointIdPool) == world.joints.count);
    base.assert(c.b3GetIdCapacity(&world.islandIdPool) == world.islands.count);
    base.assert(c.b3GetIdCapacity(&world.solverSetIdPool) == c.b3GetSolverSetCount(world));

    // Ensure the encoded body sim indices are correct.
    for (items(&world.contacts)) |*contact| {
        if (contact.contactId == c.B3_NULL_INDEX) {
            continue;
        }

        const bodyA = array.get(&world.bodies, contact.edges[0].bodyId);
        const bodyB = array.get(&world.bodies, contact.edges[1].bodyId);
        base.assert(contact.encodedBodySimA == c.b3EncodeBodySimIndex(bodyA));
        base.assert(contact.encodedBodySimB == c.b3EncodeBodySimIndex(bodyB));
    }

    var activeSetCount: c_int = 0;
    var totalBodyCount: c_int = 0;
    var totalJointCount: c_int = 0;
    var totalContactCount: c_int = 0;
    var totalIslandCount: c_int = 0;

    // Validate all solver sets
    const setCount = c.b3GetSolverSetCount(world);
    var setIndex: c_int = 0;
    while (setIndex < setCount) : (setIndex += 1) {
        const set: *c.b3SolverSet = c.b3GetSolverSet(world, setIndex);
        if (set.setIndex != c.B3_NULL_INDEX) {
            activeSetCount += 1;

            if (setIndex == c.b3_staticSet) {
                base.assert(set.contactIndices.count == 0);
                base.assert(set.islandSims.count == 0);
                base.assert(set.bodyStates.count == 0);
            } else if (setIndex == c.b3_disabledSet) {
                base.assert(set.islandSims.count == 0);
                base.assert(set.bodyStates.count == 0);
            } else if (setIndex == c.b3_awakeSet) {
                base.assert(set.bodySims.count == set.bodyStates.count);
                base.assert(set.jointSims.count == 0);
            } else {
                base.assert(set.bodyStates.count == 0);
            }

            // Validate bodies
            {
                const bodies = world.bodies.data;
                base.assert(set.bodySims.count >= 0);
                totalBodyCount += set.bodySims.count;
                for (items(&set.bodySims), 0..) |*bodySim, i| {
                    const bodyId = bodySim.bodyId;
                    base.assert(0 <= bodyId and bodyId < world.bodies.count);
                    const body: *c.b3Body = bodies + usz(bodyId);
                    base.assert(body.setIndex == setIndex);
                    base.assert(body.localIndex == i);

                    const syncedFlags = body.flags & ~(isFastFlag | bodyTransientFlags);
                    base.assert((bodySim.flags & syncedFlags) == syncedFlags);

                    const bodyState = c.b3GetBodyState(world, body);
                    if (bodyState != null) {
                        base.assert((bodyState.*.flags & syncedFlags) == syncedFlags);
                    }

                    if (body.type == c.b3_dynamicBody) {
                        base.assert(body.flags & dynamicFlag != 0);
                    }

                    if (setIndex == c.b3_disabledSet) {
                        base.assert(body.headContactKey == c.B3_NULL_INDEX);
                    }

                    // Validate body shapes
                    var prevShapeId: c_int = c.B3_NULL_INDEX;
                    var shapeId = body.headShapeId;
                    while (shapeId != c.B3_NULL_INDEX) {
                        const shape = array.get(&world.shapes, shapeId);
                        base.assert(shape.id == shapeId);
                        base.assert(shape.prevShapeId == prevShapeId);

                        if (setIndex == c.b3_disabledSet) {
                            base.assert(shape.proxyKey == c.B3_NULL_INDEX);
                        } else if (setIndex == c.b3_staticSet) {
                            base.assert(c.B3_PROXY_TYPE(shape.proxyKey) == c.b3_staticBody);
                        } else {
                            const proxyType = c.B3_PROXY_TYPE(shape.proxyKey);
                            base.assert(proxyType == c.b3_kinematicBody or proxyType == c.b3_dynamicBody);
                        }

                        prevShapeId = shapeId;
                        shapeId = shape.nextShapeId;
                    }

                    // Validate body contacts
                    var contactKey = body.headContactKey;
                    while (contactKey != c.B3_NULL_INDEX) {
                        const contactId = contactKey >> 1;
                        const edgeIndex = contactKey & 1;

                        const contact = array.get(&world.contacts, contactId);
                        base.assert(contact.setIndex != c.b3_staticSet);
                        base.assert(contact.edges[0].bodyId == bodyId or contact.edges[1].bodyId == bodyId);
                        contactKey = contact.edges[usz(edgeIndex)].nextKey;
                    }

                    // Validate body joints
                    var jointKey = body.headJointKey;
                    while (jointKey != c.B3_NULL_INDEX) {
                        const jointId = jointKey >> 1;
                        const edgeIndex = jointKey & 1;

                        const joint = array.get(&world.joints, jointId);

                        const otherEdgeIndex = edgeIndex ^ 1;

                        const otherBody = array.get(&world.bodies, joint.edges[usz(otherEdgeIndex)].bodyId);

                        if (setIndex == c.b3_disabledSet or otherBody.setIndex == c.b3_disabledSet) {
                            base.assert(joint.setIndex == c.b3_disabledSet);
                        } else if (setIndex == c.b3_staticSet and otherBody.setIndex == c.b3_staticSet) {
                            base.assert(joint.setIndex == c.b3_staticSet);
                        } else if (body.type != c.b3_dynamicBody and otherBody.type != c.b3_dynamicBody) {
                            base.assert(joint.setIndex == c.b3_staticSet);
                        } else if (setIndex == c.b3_awakeSet) {
                            base.assert(joint.setIndex == c.b3_awakeSet);
                        } else if (setIndex >= c.b3_firstSleepingSet) {
                            base.assert(joint.setIndex == setIndex);
                        }

                        const jointSim = c.b3GetJointSim(world, joint);
                        base.assert(jointSim.*.jointId == jointId);
                        base.assert(jointSim.*.bodyIdA == joint.edges[0].bodyId);
                        base.assert(jointSim.*.bodyIdB == joint.edges[1].bodyId);

                        jointKey = joint.edges[usz(edgeIndex)].nextKey;
                    }
                }
            }

            // Validate contacts
            {
                base.assert(set.contactIndices.count >= 0);
                totalContactCount += set.contactIndices.count;
                for (items(&set.contactIndices), 0..) |contactIndex, i| {
                    const contact = array.get(&world.contacts, contactIndex);
                    if (setIndex == c.b3_awakeSet) {
                        // contact should be non-touching if awake
                        // or it could be this contact hasn't been transferred yet
                        base.assert(contact.manifoldCount == 0 or (contact.flags & simStartedTouching) != 0);
                    }
                    base.assert(contact.setIndex == setIndex);
                    base.assert(contact.colorIndex == c.B3_NULL_INDEX);
                    base.assert(contact.localIndex == i);
                }
            }

            // Validate joints
            {
                base.assert(set.jointSims.count >= 0);
                totalJointCount += set.jointSims.count;
                for (items(&set.jointSims), 0..) |*jointSim, i| {
                    const joint = array.get(&world.joints, jointSim.jointId);
                    base.assert(joint.setIndex == setIndex);
                    base.assert(joint.colorIndex == c.B3_NULL_INDEX);
                    base.assert(joint.localIndex == i);
                }
            }

            // Validate islands
            {
                base.assert(set.islandSims.count >= 0);
                totalIslandCount += set.islandSims.count;
                for (items(&set.islandSims), 0..) |*islandSim, i| {
                    const island = array.get(&world.islands, islandSim.islandId);
                    base.assert(island.setIndex == setIndex);
                    base.assert(island.localIndex == i);
                }
            }
        } else {
            base.assert(set.bodySims.count == 0);
            base.assert(set.contactIndices.count == 0);
            base.assert(set.jointSims.count == 0);
            base.assert(set.islandSims.count == 0);
            base.assert(set.bodyStates.count == 0);
        }
    }

    const setIdCount = c.b3GetIdCount(&world.solverSetIdPool);
    base.assert(activeSetCount == setIdCount);

    const bodyIdCount = c.b3GetIdCount(&world.bodyIdPool);
    base.assert(totalBodyCount == bodyIdCount);

    const islandIdCount = c.b3GetIdCount(&world.islandIdPool);
    base.assert(totalIslandCount == islandIdCount);

    // Validate constraint graph
    for (&world.constraintGraph.colors, 0..) |*color, ci| {
        const colorIndex: c_int = @intCast(ci);
        var bitCount: c_int = 0;

        base.assert(color.convexContacts.count >= 0);
        totalContactCount += color.convexContacts.count;
        for (items(&color.convexContacts), 0..) |contactId, i| {
            const contact = array.get(&world.contacts, contactId);
            // contact should be touching in the constraint graph or awaiting transfer to non-touching
            base.assert(contact.manifoldCount > 0 or (contact.flags & (simStoppedTouching | simDisjoint)) != 0);
            base.assert(contact.setIndex == c.b3_awakeSet);
            base.assert(contact.colorIndex == colorIndex);
            base.assert(contact.localIndex == i);

            bitCount += validateGraphBodies(world, color, colorIndex, contact.edges[0].bodyId, contact.edges[1].bodyId);
        }

        totalContactCount += color.contacts.count;
        for (items(&color.contacts), 0..) |*spec, i| {
            const contactId = spec.contactId;
            const contact = array.get(&world.contacts, contactId);
            // contact should be touching in the constraint graph or awaiting transfer to non-touching
            base.assert(contact.manifoldCount > 0 or (contact.flags & (simStoppedTouching | simDisjoint)) != 0);
            base.assert(contact.setIndex == c.b3_awakeSet);
            base.assert(contact.colorIndex == colorIndex);
            base.assert(contact.localIndex == i);

            bitCount += validateGraphBodies(world, color, colorIndex, contact.edges[0].bodyId, contact.edges[1].bodyId);
        }

        base.assert(color.jointSims.count >= 0);
        totalJointCount += color.jointSims.count;
        for (items(&color.jointSims), 0..) |*jointSim, i| {
            const joint = array.get(&world.joints, jointSim.jointId);
            base.assert(joint.setIndex == c.b3_awakeSet);
            base.assert(joint.colorIndex == colorIndex);
            base.assert(joint.localIndex == i);

            bitCount += validateGraphBodies(world, color, colorIndex, joint.edges[0].bodyId, joint.edges[1].bodyId);
        }

        // Validate the bit population for this graph color
        base.assert(bitCount == c.b3CountSetBits(&color.bodySet));
    }

    const contactIdCount = c.b3GetIdCount(&world.contactIdPool);
    base.assert(totalContactCount == contactIdCount);
    base.assert(totalContactCount == @as(c_int, @bitCast(world.broadPhase.pairSet.count)));

    const jointIdCount = c.b3GetIdCount(&world.jointIdPool);
    base.assert(totalJointCount == jointIdCount);

    // Validate shapes: the C keeps a check of every shape's body linkage under #if 0
    // because it is very slow on compounds.
}

/// A graph color's body bits for one constraint's two bodies. Returns how many bits they account for.
fn validateGraphBodies(world: *c.b3World, color: *c.b3GraphColor, colorIndex: c_int, bodyIdA: c_int, bodyIdB: c_int) c_int {
    if (colorIndex >= c.B3_OVERFLOW_INDEX) return 0;

    const bodyA = array.get(&world.bodies, bodyIdA);
    const bodyB = array.get(&world.bodies, bodyIdB);
    base.assert(c.b3GetBit(&color.bodySet, @bitCast(bodyIdA)) == (bodyA.type == c.b3_dynamicBody));
    base.assert(c.b3GetBit(&color.bodySet, @bitCast(bodyIdB)) == (bodyB.type == c.b3_dynamicBody));

    var bitCount: c_int = 0;
    bitCount += if (bodyA.type == c.b3_dynamicBody) 1 else 0;
    bitCount += if (bodyB.type == c.b3_dynamicBody) 1 else 0;
    return bitCount;
}

/// Validate contact touching status.
pub export fn b3ValidateContacts(world: *c.b3World) void {
    if (!validation) return;

    const graph = &world.constraintGraph;
    const contactCount = world.contacts.count;
    base.assert(contactCount == c.b3GetIdCapacity(&world.contactIdPool));
    var allocatedContactCount: c_int = 0;

    for (items(&world.contacts), 0..) |*contact, i| {
        const contactIndex: c_int = @intCast(i);
        if (contact.contactId == c.B3_NULL_INDEX) {
            continue;
        }

        base.assert(contact.contactId == contactIndex);

        allocatedContactCount += 1;

        const touching = (contact.flags & contactTouchingFlag) != 0;

        const setId = contact.setIndex;
        const set = c.b3GetSolverSet(world, setId);

        if (setId == c.b3_awakeSet) {
            if (touching) {
                base.assert(0 <= contact.colorIndex and contact.colorIndex < c.B3_GRAPH_COLOR_COUNT);

                const color = &graph.colors[usz(contact.colorIndex)];
                if ((contact.flags & simMeshContact) != 0 or contact.colorIndex == c.B3_OVERFLOW_INDEX) {
                    const contactId = array.get(&color.contacts, contact.localIndex).contactId;
                    base.assert(contactId == contactIndex);
                } else {
                    const contactId = array.get(&color.convexContacts, contact.localIndex).*;
                    base.assert(contactId == contactIndex);
                }
            } else {
                base.assert(contact.colorIndex == c.B3_NULL_INDEX);
                base.assert(contact.manifolds == null);
                base.assert(contact.manifoldCount == 0);

                const index = array.get(&set.*.contactIndices, contact.localIndex);
                base.assert(index.* == contactIndex);
            }
        } else if (setId >= c.b3_firstSleepingSet) {
            // Only touching contacts allowed in a sleeping set
            base.assert(touching == true);
            base.assert(contact.manifolds != null);
            base.assert(contact.manifoldCount > 0);
            const index = array.get(&set.*.contactIndices, contact.localIndex);
            base.assert(index.* == contactIndex);
        } else {
            // Sleeping and non-touching contacts belong in the disabled set
            base.assert(touching == false and setId == c.b3_disabledSet);
            base.assert(contact.manifolds == null);
            base.assert(contact.manifoldCount == 0);
            const index = array.get(&set.*.contactIndices, contact.localIndex);
            base.assert(index.* == contactIndex);
        }

        if (contact.flags & simMeshContact != 0) {
            const triangleCache = &contact.unnamed_0.meshContact.triangleCache;
            const cacheCount = triangleCache.count;
            if (cacheCount > 0) {
                base.assert(triangleCache.data != null);
                base.assert(triangleCache.capacity >= cacheCount);

                const shapeA = array.get(&world.shapes, contact.shapeIdA);
                var triangleCount: c_int = undefined;
                if (shapeA.type == c.b3_meshShape) {
                    triangleCount = shapeA.unnamed_0.mesh.data.*.triangleCount;
                } else if (shapeA.type == c.b3_heightShape) {
                    triangleCount = c.b3GetHeightFieldTriangleCount(shapeA.unnamed_0.heightField);
                } else {
                    base.assert(shapeA.type == c.b3_compoundShape);
                    const child = c.b3GetCompoundChild(shapeA.unnamed_0.compound, contact.childIndex);
                    base.assert(child.type == c.b3_meshShape);

                    triangleCount = child.unnamed_0.mesh.data.*.triangleCount;
                }

                for (items(triangleCache)) |*entry| {
                    const triangleIndex = entry.triangleIndex;
                    base.assert(0 <= triangleIndex and triangleIndex < triangleCount);
                }
            }
        }
    }

    const contactIdCount = c.b3GetIdCount(&world.contactIdPool);
    base.assert(allocatedContactCount == contactIdCount);
}
