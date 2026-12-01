//! Port of src/island.c.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

/// B3_ENABLE_VALIDATION: upstream validates in its debug CI builds (BOX3D_VALIDATE);
/// the Zig ports' debug switch is -Dassert=true.
const validation = @import("build_options").assert;

/// B3_VALIDATE.
inline fn validate(ok: bool) void {
    if (validation) base.assert(ok);
}

/// A b3Array's live elements as a slice; data is NULL while nothing was pushed.
fn items(a: anytype) []std.meta.Child(@FieldType(@TypeOf(a.*), "data")) {
    return if (a.count > 0) a.data[0..@intCast(a.count)] else &.{};
}

pub export fn b3CreateIsland(world: *c.b3World, setIndex: c_int) *c.b3Island {
    base.assert(setIndex == c.b3_awakeSet or setIndex >= c.b3_firstSleepingSet);

    const islandId = c.b3AllocId(&world.islandIdPool);

    if (islandId == world.islands.count) {
        array.push(&world.islands, .{});
    } else {
        base.assert(world.islands.data[@intCast(islandId)].setIndex == c.B3_NULL_INDEX);
    }

    const set = c.b3GetSolverSet(world, setIndex);

    const island = array.get(&world.islands, islandId);
    island.setIndex = setIndex;
    island.localIndex = set.*.islandSims.count;
    island.islandId = islandId;
    array.create(&island.bodies);
    array.create(&island.contacts);
    array.create(&island.joints);
    island.constraintRemoveCount = 0;

    const islandSim = array.emplace(&set.*.islandSims);
    islandSim.islandId = islandId;

    return island;
}

pub export fn b3DestroyIsland(world: *c.b3World, islandId: c_int) void {
    if (world.splitIslandId == islandId) {
        world.splitIslandId = c.B3_NULL_INDEX;
    }

    // assume island is empty
    const island = array.get(&world.islands, islandId);
    const set = c.b3GetSolverSet(world, island.setIndex);
    {
        const localIndex = island.localIndex;
        const lastIndex = set.*.islandSims.count - 1;
        base.assert(0 <= localIndex and localIndex <= lastIndex);
        const islandSims = set.*.islandSims.data;
        const moveIslandId = islandSims[@intCast(lastIndex)].islandId;
        islandSims[@intCast(localIndex)] = islandSims[@intCast(lastIndex)];
        world.islands.data[@intCast(moveIslandId)].localIndex = localIndex;
        set.*.islandSims.count -= 1;
    }

    // Free island and id (preserve island generation)
    array.destroy(&island.bodies);
    array.destroy(&island.contacts);
    array.destroy(&island.joints);
    island.constraintRemoveCount = 0;
    island.localIndex = c.B3_NULL_INDEX;
    island.islandId = c.B3_NULL_INDEX;
    island.setIndex = c.B3_NULL_INDEX;

    c.b3FreeId(&world.islandIdPool, islandId);
}

fn mergeIslands(world: *c.b3World, islandIdA: c_int, islandIdB: c_int) c_int {
    if (islandIdA == islandIdB) {
        return islandIdA;
    }

    if (islandIdA == c.B3_NULL_INDEX) {
        base.assert(islandIdB != c.B3_NULL_INDEX);
        return islandIdB;
    }

    if (islandIdB == c.B3_NULL_INDEX) {
        base.assert(islandIdA != c.B3_NULL_INDEX);
        return islandIdA;
    }

    const islandA = array.get(&world.islands, islandIdA);
    const islandB = array.get(&world.islands, islandIdB);

    // Keep the biggest island to reduce cache misses
    const keepA = islandA.bodies.count >= islandB.bodies.count;
    const bigIsland = if (keepA) islandA else islandB;
    const smallIsland = if (keepA) islandB else islandA;

    const bigIslandId = bigIsland.islandId;
    array.reserve(&bigIsland.bodies, bigIsland.bodies.count + smallIsland.bodies.count);

    // Move bodies from smaller island to larger island
    for (items(&smallIsland.bodies)) |bodyId| {
        const body = array.get(&world.bodies, bodyId);
        validate(body.islandId == smallIsland.islandId);
        body.islandId = bigIslandId;
        body.islandIndex = bigIsland.bodies.count;
        array.push(&bigIsland.bodies, bodyId);
    }

    // Migrate contacts from smaller island to larger island
    if (smallIsland.contacts.count > 0) {
        array.reserve(&bigIsland.contacts, bigIsland.contacts.count + smallIsland.contacts.count);

        for (items(&smallIsland.contacts)) |link| {
            const contact = array.get(&world.contacts, link.contactId);
            contact.islandId = bigIslandId;
            contact.islandIndex = bigIsland.contacts.count;
            array.push(&bigIsland.contacts, link);
        }
    }

    // Migrate joints from smaller island to larger island
    if (smallIsland.joints.count > 0) {
        array.reserve(&bigIsland.joints, bigIsland.joints.count + smallIsland.joints.count);

        for (items(&smallIsland.joints)) |link| {
            const joint = array.get(&world.joints, link.jointId);
            joint.islandId = bigIslandId;
            joint.islandIndex = bigIsland.joints.count;
            array.push(&bigIsland.joints, link);
        }
    }

    // Track removed constraints
    bigIsland.constraintRemoveCount += smallIsland.constraintRemoveCount;

    b3DestroyIsland(world, smallIsland.islandId);

    b3ValidateIsland(world, bigIslandId);

    return bigIslandId;
}

fn addContactToIsland(world: *c.b3World, islandId: c_int, contact: *c.b3Contact) void {
    base.assert(contact.islandId == c.B3_NULL_INDEX);
    base.assert(contact.islandIndex == c.B3_NULL_INDEX);

    const island = array.get(&world.islands, islandId);

    contact.islandId = islandId;
    contact.islandIndex = island.contacts.count;

    array.push(&island.contacts, .{
        .contactId = contact.contactId,
        .bodyIdA = contact.edges[0].bodyId,
        .bodyIdB = contact.edges[1].bodyId,
    });

    b3ValidateIsland(world, islandId);
}

/// Link a contact into an island.
pub export fn b3LinkContact(world: *c.b3World, contact: *c.b3Contact) void {
    base.assert((contact.flags & c.b3_contactTouchingFlag) != 0);

    const bodyIdA = contact.edges[0].bodyId;
    const bodyIdB = contact.edges[1].bodyId;

    const bodyA = array.get(&world.bodies, bodyIdA);
    const bodyB = array.get(&world.bodies, bodyIdB);

    base.assert(bodyA.setIndex != c.b3_disabledSet and bodyB.setIndex != c.b3_disabledSet);
    base.assert(bodyA.setIndex != c.b3_staticSet or bodyB.setIndex != c.b3_staticSet);

    // Wake bodyB if bodyA is awake and bodyB is sleeping
    if (bodyA.setIndex == c.b3_awakeSet and bodyB.setIndex >= c.b3_firstSleepingSet) {
        c.b3WakeSolverSet(world, bodyB.setIndex);
    }

    // Wake bodyA if bodyB is awake and bodyA is sleeping
    if (bodyB.setIndex == c.b3_awakeSet and bodyA.setIndex >= c.b3_firstSleepingSet) {
        c.b3WakeSolverSet(world, bodyA.setIndex);
    }

    const islandIdA = bodyA.islandId;
    const islandIdB = bodyB.islandId;

    // Static bodies have null island indices.
    base.assert(bodyA.setIndex != c.b3_staticSet or islandIdA == c.B3_NULL_INDEX);
    base.assert(bodyB.setIndex != c.b3_staticSet or islandIdB == c.B3_NULL_INDEX);
    base.assert(islandIdA != c.B3_NULL_INDEX or islandIdB != c.B3_NULL_INDEX);

    // Merge islands. This will destroy one of the islands.
    const finalIslandId = mergeIslands(world, islandIdA, islandIdB);

    // Add contact to the island that survived
    addContactToIsland(world, finalIslandId, contact);
}

/// This is called when a contact no longer has contact points or when a contact is destroyed.
pub export fn b3UnlinkContact(world: *c.b3World, contact: *c.b3Contact) void {
    base.assert(contact.islandId != c.B3_NULL_INDEX);

    // remove from island
    const islandId = contact.islandId;
    const island = array.get(&world.islands, islandId);

    const removeIndex = contact.islandIndex;
    base.assert(0 <= removeIndex and removeIndex < island.contacts.count);
    base.assert(island.contacts.data[@intCast(removeIndex)].contactId == contact.contactId);

    const movedIndex = array.removeSwap(&island.contacts, removeIndex);
    if (movedIndex != c.B3_NULL_INDEX) {
        // Fix islandIndex on the contact that was swapped into removeIndex
        const movedLink = &island.contacts.data[@intCast(removeIndex)];
        const movedContact = array.get(&world.contacts, movedLink.contactId);
        base.assert(movedContact.islandIndex == movedIndex);
        movedContact.islandIndex = removeIndex;
    }

    contact.islandId = c.B3_NULL_INDEX;
    contact.islandIndex = c.B3_NULL_INDEX;
    island.constraintRemoveCount += 1;

    b3ValidateIsland(world, islandId);
}

fn addJointToIsland(world: *c.b3World, islandId: c_int, joint: *c.b3Joint) void {
    base.assert(joint.islandId == c.B3_NULL_INDEX);
    base.assert(joint.islandIndex == c.B3_NULL_INDEX);

    const island = array.get(&world.islands, islandId);

    joint.islandId = islandId;
    joint.islandIndex = island.joints.count;

    array.push(&island.joints, .{
        .jointId = joint.jointId,
        .bodyIdA = joint.edges[0].bodyId,
        .bodyIdB = joint.edges[1].bodyId,
    });

    b3ValidateIsland(world, islandId);
}

pub export fn b3LinkJoint(world: *c.b3World, joint: *c.b3Joint) void {
    const bodyA = array.get(&world.bodies, joint.edges[0].bodyId);
    const bodyB = array.get(&world.bodies, joint.edges[1].bodyId);

    base.assert(bodyA.type == c.b3_dynamicBody or bodyB.type == c.b3_dynamicBody);

    if (bodyA.setIndex == c.b3_awakeSet and bodyB.setIndex >= c.b3_firstSleepingSet) {
        c.b3WakeSolverSet(world, bodyB.setIndex);
    } else if (bodyB.setIndex == c.b3_awakeSet and bodyA.setIndex >= c.b3_firstSleepingSet) {
        c.b3WakeSolverSet(world, bodyA.setIndex);
    }

    const islandIdA = bodyA.islandId;
    const islandIdB = bodyB.islandId;

    base.assert(islandIdA != c.B3_NULL_INDEX or islandIdB != c.B3_NULL_INDEX);

    // Merge islands. This will destroy one of the islands.
    const finalIslandId = mergeIslands(world, islandIdA, islandIdB);

    // Add joint the island that survived
    addJointToIsland(world, finalIslandId, joint);
}

pub export fn b3UnlinkJoint(world: *c.b3World, joint: *c.b3Joint) void {
    if (joint.islandId == c.B3_NULL_INDEX) {
        return;
    }

    // remove from island
    const islandId = joint.islandId;
    const island = array.get(&world.islands, islandId);

    const removeIndex = joint.islandIndex;
    base.assert(0 <= removeIndex and removeIndex < island.joints.count);
    base.assert(island.joints.data[@intCast(removeIndex)].jointId == joint.jointId);

    const movedIndex = array.removeSwap(&island.joints, removeIndex);
    if (movedIndex != c.B3_NULL_INDEX) {
        // Fix islandIndex on the joint that was swapped into removeIndex
        const movedLink = &island.joints.data[@intCast(removeIndex)];
        const movedJoint = array.get(&world.joints, movedLink.jointId);
        base.assert(movedJoint.islandIndex == movedIndex);
        movedJoint.islandIndex = removeIndex;
    }

    joint.islandId = c.B3_NULL_INDEX;
    joint.islandIndex = c.B3_NULL_INDEX;
    island.constraintRemoveCount += 1;

    b3ValidateIsland(world, islandId);
}

/// Find parent of a node. Use path halving to speed up further queries.
fn findParent(parents: []c_int, start: c_int) c_int {
    var node = start;
    // Walk the chain of parents to find the node that is its own parent (the root)
    while (parents[@intCast(node)] != node) {
        const grandParent = parents[@intCast(parents[@intCast(node)])];
        parents[@intCast(node)] = grandParent;
        node = grandParent;
    }

    return node;
}

/// Connect the components containing node1 and node2.
/// Uses rank to keep tree balanced. Tracks per-component contact and joint counts.
fn islandUnion(parents: []c_int, ranks: []c_int, node1: c_int, node2: c_int, contactCounts: []c_int, jointCounts: []c_int) void {
    const root1: usize = @intCast(findParent(parents, node1));
    const root2: usize = @intCast(findParent(parents, node2));
    if (root1 != root2) {
        if (ranks[root1] < ranks[root2]) {
            parents[root1] = @intCast(root2);
            contactCounts[root2] += contactCounts[root1];
            jointCounts[root2] += jointCounts[root1];
        } else if (ranks[root1] > ranks[root2]) {
            parents[root2] = @intCast(root1);
            contactCounts[root1] += contactCounts[root2];
            jointCounts[root1] += jointCounts[root2];
        } else {
            parents[root2] = @intCast(root1);
            ranks[root1] += 1;
            contactCounts[root1] += contactCounts[root2];
            jointCounts[root1] += jointCounts[root2];
        }
    }
}

/// `count` ints from the world's stack arena.
fn stackInts(alloc: *c.b3Stack, count: c_int, name: [*:0]const u8) []c_int {
    const mem: [*]c_int = @ptrCast(@alignCast(c.b3StackAlloc(alloc, @intCast(@as(usize, @intCast(count)) * @sizeOf(c_int)), name).?));
    return mem[0..@intCast(count)];
}

/// The body ids at either end of a contact or joint link, and whether each body
/// is in the island (static bodies are not): one pass of the union over constraints.
fn unionLinks(world: *c.b3World, links: anytype, parents: []c_int, ranks: []c_int, contactCounts: []c_int, jointCounts: []c_int, counts: []c_int) void {
    const bodies = world.bodies.data;
    for (links) |link| {
        const bodyIdA = link.bodyIdA;
        const bodyIdB = link.bodyIdB;
        validate(0 <= bodyIdA and bodyIdA < world.bodies.count);
        validate(0 <= bodyIdB and bodyIdB < world.bodies.count);
        const bodyA = &bodies[@intCast(bodyIdA)];
        const bodyB = &bodies[@intCast(bodyIdB)];
        const islandIndexA = bodyA.islandIndex;
        const islandIndexB = bodyB.islandIndex;

        // Only connect non-static bodies
        if (islandIndexA != c.B3_NULL_INDEX and islandIndexB != c.B3_NULL_INDEX) {
            validate(0 <= islandIndexA and islandIndexA < parents.len);
            validate(0 <= islandIndexB and islandIndexB < parents.len);
            islandUnion(parents, ranks, islandIndexA, islandIndexB, contactCounts, jointCounts);
            const root = findParent(parents, islandIndexA);
            counts[@intCast(root)] += 1;
        } else {
            const islandIndex = if (islandIndexA != c.B3_NULL_INDEX) islandIndexA else islandIndexB;
            const root = findParent(parents, islandIndex);
            counts[@intCast(root)] += 1;
        }
    }
}

/// Moves each link of a split island to the new island of its bodies.
/// `constraints` is world.contacts or world.joints, `field` the matching island array.
fn assignLinks(world: *c.b3World, links: anytype, constraints: anytype, comptime field: []const u8, comptime idField: []const u8) void {
    for (links) |*link| {
        const constraint = array.get(constraints, @field(link, idField));

        // Static bodies don't have an island id.
        const bodyA = array.get(&world.bodies, link.bodyIdA);
        const bodyB = array.get(&world.bodies, link.bodyIdB);
        const targetIslandId = if (bodyA.islandId != c.B3_NULL_INDEX) bodyA.islandId else bodyB.islandId;

        const targetIsland = array.get(&world.islands, targetIslandId);
        const target = &@field(targetIsland, field);
        constraint.islandId = targetIslandId;
        constraint.islandIndex = target.count;

        // Ensure the array has the correct capacity
        validate(target.count < target.capacity);
        array.push(target, link.*);
    }
}

/// This uses union-find.
/// https://en.wikipedia.org/wiki/Disjoint-set_data_structure
pub export fn b3SplitIsland(world: *c.b3World, baseId: c_int) void {
    const baseIsland = array.get(&world.islands, baseId);
    base.assert(baseIsland.constraintRemoveCount > 0);
    base.assert(baseIsland.setIndex == c.b3_awakeSet);

    b3ValidateIsland(world, baseId);

    // Cache base island fields before b3CreateIsland, which may reallocate
    // world->islands and invalidate the baseIsland pointer.
    // Each detached array is freed by its own data pointer and capacity.
    const baseBodyCount = baseIsland.bodies.count;
    var baseBodies = baseIsland.bodies;
    const baseBodyIds = items(&baseIsland.bodies);

    var baseContactArray = baseIsland.contacts;
    const baseContacts = items(&baseIsland.contacts);

    var baseJointArray = baseIsland.joints;
    const baseJoints = items(&baseIsland.joints);

    const alloc = &world.stack;

    // No lock is needed because I ensure the allocator is not used while this task is active.
    // Allocate contactCounts and jointCounts before ranks so ranks can be freed first (LIFO arena).
    const parents = stackInts(alloc, baseBodyCount, "parents");
    const contactCounts = stackInts(alloc, baseBodyCount, "contact counts");
    const jointCounts = stackInts(alloc, baseBodyCount, "joint counts");
    const ranks = stackInts(alloc, baseBodyCount, "ranks");
    for (parents, ranks, contactCounts, jointCounts, 0..) |*parent, *rank, *contactCount, *jointCount, i| {
        parent.* = @intCast(i);
        rank.* = 0;
        contactCount.* = 0;
        jointCount.* = 0;
    }

    // Union over contacts, tracking per-component contact counts
    unionLinks(world, baseContacts, parents, ranks, contactCounts, jointCounts, contactCounts);

    // Union over joints, tracking per-component joint counts
    unionLinks(world, baseJoints, parents, ranks, contactCounts, jointCounts, jointCounts);

    // Done with ranks
    c.b3StackFree(alloc, ranks.ptr);

    // Flatten all parent indices and count connected components.
    var componentCount: c_int = 0;
    for (0..parents.len) |i| {
        parents[i] = findParent(parents, @intCast(i));
        if (parents[i] == i) {
            componentCount += 1;
        }
    }

    // Island is still fully connected, no split needed.
    if (componentCount == 1) {
        baseIsland.constraintRemoveCount = 0;
        c.b3StackFree(alloc, jointCounts.ptr);
        c.b3StackFree(alloc, contactCounts.ptr);
        c.b3StackFree(alloc, parents.ptr);
        return;
    }

    // Detach body/contact/joint arrays from base island so b3DestroyIsland won't free them
    array.create(&baseIsland.bodies);
    array.create(&baseIsland.contacts);
    array.create(&baseIsland.joints);

    // baseIsland is not used below: b3CreateIsland may reallocate world.islands.

    // Map from body index to new island index. Only set for root bodies.
    const rootMap = stackInts(alloc, baseBodyCount, "root map");
    @memset(rootMap, c.B3_NULL_INDEX);

    const componentBodyCounts = stackInts(alloc, componentCount, "component body counts");
    const componentContactCounts = stackInts(alloc, componentCount, "component contact counts");
    const componentJointCounts = stackInts(alloc, componentCount, "component joint counts");
    var islandCount: c_int = 0;

    // Find the root body for each body and create islands as needed.
    // Extract per-component counts from the root nodes' accumulated counts.
    for (parents) |rootIndex| {
        const root: usize = @intCast(rootIndex);
        if (rootMap[root] == c.B3_NULL_INDEX) {
            const island: usize = @intCast(islandCount);
            rootMap[root] = islandCount;
            componentBodyCounts[island] = 0;
            componentContactCounts[island] = contactCounts[root];
            componentJointCounts[island] = jointCounts[root];
            islandCount += 1;
        }

        componentBodyCounts[@intCast(rootMap[root])] += 1;
    }

    base.assert(islandCount == componentCount);

    // Map from new island index to island id
    const islandIds = stackInts(alloc, islandCount, "island ids");

    // Create new islands and reserve body/contact/joint arrays
    for (islandIds, componentBodyCounts, componentContactCounts, componentJointCounts) |*islandId, bodyCount, contactCount, jointCount| {
        // WARNING: this invalidates baseIsland pointer
        const newIsland = b3CreateIsland(world, c.b3_awakeSet);
        islandId.* = newIsland.islandId;

        // Reserve arrays to avoid wasteful growth and memcpy.
        array.reserve(&newIsland.bodies, bodyCount);
        array.reserve(&newIsland.contacts, contactCount);
        array.reserve(&newIsland.joints, jointCount);
    }

    // Assign bodies to new islands
    for (0..parents.len) |i| {
        const bodyId = baseBodyIds[i];
        const root = findParent(parents, @intCast(i));
        const newIslandId = islandIds[@intCast(rootMap[@intCast(root)])];

        const body = array.get(&world.bodies, bodyId);
        const newIsland = array.get(&world.islands, newIslandId);

        body.islandId = newIslandId;
        body.islandIndex = newIsland.bodies.count;

        // Ensure the array has the correct capacity
        validate(newIsland.bodies.count < newIsland.bodies.capacity);
        array.push(&newIsland.bodies, bodyId);
    }

    // Assign contacts to the island of their bodies
    assignLinks(world, baseContacts, &world.contacts, "contacts", "contactId");

    // Assign joints to the island of their bodies
    assignLinks(world, baseJoints, &world.joints, "joints", "jointId");

    // Destroy the base island
    b3DestroyIsland(world, baseId);

    // Free the detached arrays manually
    array.destroy(&baseBodies);
    array.destroy(&baseContactArray);
    array.destroy(&baseJointArray);

    // Free arena items in LIFO order
    c.b3StackFree(alloc, islandIds.ptr);
    c.b3StackFree(alloc, componentJointCounts.ptr);
    c.b3StackFree(alloc, componentContactCounts.ptr);
    c.b3StackFree(alloc, componentBodyCounts.ptr);
    c.b3StackFree(alloc, rootMap.ptr);
    c.b3StackFree(alloc, jointCounts.ptr);
    c.b3StackFree(alloc, contactCounts.ptr);
    c.b3StackFree(alloc, parents.ptr);
}

/// Split an island because some contacts and/or joints have been removed.
/// This is called during the constraint solve while islands are not being touched. This uses union find and
/// touches a lot of memory, so it can be slow.
/// Note: contacts/joints connected to static bodies must belong to an island but don't affect island connectivity
/// Note: static bodies are never in an island
/// Note: this task interacts with some allocators without locks under the assumption that no other tasks
/// are interacting with these data structures.
pub export fn b3SplitIslandTask(context: ?*anyopaque) void {
    const ticks = c.b3GetTicks();
    const world: *c.b3World = @ptrCast(@alignCast(context.?));

    base.assert(world.splitIslandId != c.B3_NULL_INDEX);

    b3SplitIsland(world, world.splitIslandId);

    world.splitIslandId = c.B3_NULL_INDEX;
    world.profile.splitIslands += c.b3GetMilliseconds(ticks);
}

pub export fn b3ValidateIsland(world: *c.b3World, islandId: c_int) void {
    if (!validation) return;

    if (islandId == c.B3_NULL_INDEX) {
        return;
    }

    const island = array.get(&world.islands, islandId);
    base.assert(island.islandId == islandId);
    base.assert(island.setIndex != c.B3_NULL_INDEX);

    {
        base.assert(island.bodies.count > 0);
        base.assert(island.bodies.count <= c.b3GetIdCount(&world.bodyIdPool));

        for (0..@intCast(island.bodies.count)) |i| {
            const body = array.get(&world.bodies, island.bodies.data[i]);
            base.assert(body.islandId == islandId);
            base.assert(body.islandIndex == i);
            base.assert(body.setIndex == island.setIndex);
        }
    }

    if (island.contacts.count > 0) {
        base.assert(island.contacts.count <= c.b3GetIdCount(&world.contactIdPool));

        for (0..@intCast(island.contacts.count)) |i| {
            const link = &island.contacts.data[i];
            const contact = array.get(&world.contacts, link.contactId);
            base.assert(contact.setIndex == island.setIndex);
            base.assert(contact.islandId == islandId);
            base.assert(contact.islandIndex == i);
        }
    }

    if (island.joints.count > 0) {
        base.assert(island.joints.count <= c.b3GetIdCount(&world.jointIdPool));

        for (0..@intCast(island.joints.count)) |i| {
            const link = &island.joints.data[i];
            const joint = array.get(&world.joints, link.jointId);
            base.assert(joint.setIndex == island.setIndex);
            base.assert(joint.islandId == islandId);
            base.assert(joint.islandIndex == i);
        }
    }
}
