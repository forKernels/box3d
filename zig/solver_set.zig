//! Port of src/solver_set.c.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

/// memcpy of one struct, padding included, as the C does.
fn copy(dst: anytype, src: @TypeOf(dst)) void {
    @memcpy(std.mem.asBytes(dst), std.mem.asBytes(src));
}

fn bit(id: c_int) u32 {
    return @intCast(id);
}

pub export fn b3DestroySolverSet(world: *c.b3World, setIndex: c_int) void {
    const set = c.b3GetSolverSet(world, setIndex);

    array.destroy(&set.*.bodySims);
    array.destroy(&set.*.bodyStates);
    array.destroy(&set.*.contactIndices);
    array.destroy(&set.*.jointSims);
    array.destroy(&set.*.islandSims);

    c.b3FreeId(&world.solverSetIdPool, setIndex);
    set.* = .{};
    set.*.setIndex = c.B3_NULL_INDEX;
}

/// Wake a solver set. Does not merge islands.
/// Contacts can be in several places:
/// 1. non-touching contacts in the disabled set
/// 2. non-touching contacts already in the awake set
/// 3. touching contacts in the sleeping set
/// This handles contact types 1 and 3. Type 2 doesn't need any action.
pub export fn b3WakeSolverSet(world: *c.b3World, setIndex: c_int) void {
    base.assert(setIndex >= c.b3_firstSleepingSet);
    const set = c.b3GetSolverSet(world, setIndex);
    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    const disabledSet = c.b3GetSolverSet(world, c.b3_disabledSet);

    const bodyCount: usize = @intCast(set.*.bodySims.count);
    for (0..bodyCount) |i| {
        const simSrc = array.get(&set.*.bodySims, @intCast(i));

        const body = array.get(&world.bodies, simSrc.bodyId);
        base.assert(body.setIndex == setIndex);
        body.setIndex = c.b3_awakeSet;
        body.localIndex = awakeSet.*.bodySims.count;

        // Reset sleep timer
        body.sleepTime = 0.0;

        const simDst = array.emplace(&awakeSet.*.bodySims);
        copy(simDst, simSrc);

        const state = array.emplace(&awakeSet.*.bodyStates);
        state.* = c.b3_identityBodyState;
        state.flags = body.flags;

        // Move non-touching contacts from disabled set to awake set.
        const encodedBodySimIndex = body.localIndex;
        var contactKey = body.headContactKey;
        while (contactKey != c.B3_NULL_INDEX) {
            const edgeIndex: usize = @intCast(contactKey & 1);
            const contactId = contactKey >> 1;

            const contact = array.get(&world.contacts, contactId);
            contactKey = contact.edges[edgeIndex].nextKey;

            if (contact.setIndex != c.b3_disabledSet) {
                base.assert(contact.setIndex == c.b3_awakeSet or contact.setIndex == setIndex);

                // If this contact is awake but not touching I need to fixup the body sim index here.
                if (contact.setIndex == c.b3_awakeSet) {
                    base.assert(contact.colorIndex == c.B3_NULL_INDEX);
                    if (edgeIndex == 0) {
                        contact.encodedBodySimA = encodedBodySimIndex;
                    } else {
                        contact.encodedBodySimB = encodedBodySimIndex;
                    }
                }

                continue;
            }

            const localIndex = contact.localIndex;

            base.assert(0 <= localIndex and localIndex < disabledSet.*.contactIndices.count);
            base.assert(disabledSet.*.contactIndices.data[@intCast(localIndex)] == contactId);

            base.assert((contact.flags & c.b3_contactTouchingFlag) == 0 and contact.manifoldCount == 0);

            contact.setIndex = c.b3_awakeSet;
            contact.localIndex = awakeSet.*.contactIndices.count;
            array.push(&awakeSet.*.contactIndices, contactId);

            if (edgeIndex == 0) {
                contact.encodedBodySimA = encodedBodySimIndex;
            } else {
                contact.encodedBodySimB = encodedBodySimIndex;
            }

            const movedLocalIndex = array.removeSwap(&disabledSet.*.contactIndices, localIndex);
            if (movedLocalIndex != c.B3_NULL_INDEX) {
                // fix moved element
                const movedContactIndex = disabledSet.*.contactIndices.data[@intCast(localIndex)];
                const movedContact = array.get(&world.contacts, movedContactIndex);
                base.assert(movedContact.localIndex == movedLocalIndex);
                movedContact.localIndex = localIndex;
            }
        }
    }

    // Transfer touching contacts from sleeping set to constraint graph.
    {
        const contactCount: usize = @intCast(set.*.contactIndices.count);
        for (0..contactCount) |i| {
            const contactIndex = set.*.contactIndices.data[i];
            const contact = array.get(&world.contacts, contactIndex);
            base.assert(contact.flags & c.b3_contactTouchingFlag != 0);
            base.assert(contact.flags & c.b3_simTouchingFlag != 0);
            base.assert(contact.setIndex == setIndex);
            c.b3AddContactToGraph(world, contact);
            contact.setIndex = c.b3_awakeSet;
        }
    }

    // transfer joints from sleeping set to awake set
    {
        const jointCount: usize = @intCast(set.*.jointSims.count);
        for (0..jointCount) |i| {
            const jointSim = array.get(&set.*.jointSims, @intCast(i));
            const joint = array.get(&world.joints, jointSim.jointId);
            base.assert(joint.setIndex == setIndex);
            c.b3AddJointToGraph(world, jointSim, joint);
            joint.setIndex = c.b3_awakeSet;
        }
    }

    // transfer island from sleeping set to awake set
    // Usually a sleeping set has only one island, but it is possible
    // that joints are created between sleeping islands and they
    // are moved to the same sleeping set.
    {
        const islandCount: usize = @intCast(set.*.islandSims.count);
        for (0..islandCount) |i| {
            const islandSrc = array.get(&set.*.islandSims, @intCast(i));
            const island = array.get(&world.islands, islandSrc.islandId);
            island.setIndex = c.b3_awakeSet;
            island.localIndex = awakeSet.*.islandSims.count;
            const islandDst = array.emplace(&awakeSet.*.islandSims);
            copy(islandDst, islandSrc);
        }
    }

    // destroy the sleeping set
    b3DestroySolverSet(world, setIndex);
}

pub export fn b3TrySleepIsland(world: *c.b3World, islandId: c_int) void {
    const island = array.get(&world.islands, islandId);
    base.assert(island.setIndex == c.b3_awakeSet);

    // Cannot put an island to sleep while it has a pending split and more than one body.
    if (island.constraintRemoveCount > 0 and island.bodies.count > 1) {
        return;
    }

    // island is sleeping
    // - create new sleeping solver set
    // - move island to sleeping solver set
    // - identify non-touching contacts that should move to sleeping solver set or disabled set
    // - remove old island
    // - fix island
    const sleepSetId = c.b3AllocId(&world.solverSetIdPool);
    if (sleepSetId == c.b3GetSolverSetCount(world)) {
        array.push(&world.sleepingSets, .{ .setIndex = c.B3_NULL_INDEX });
    }

    const sleepSet = c.b3GetSolverSet(world, sleepSetId);
    sleepSet.* = .{};

    const awakeSet = c.b3GetFixedSolverSet(world, c.b3_awakeSet);
    const disabledSet = c.b3GetFixedSolverSet(world, c.b3_disabledSet);
    base.assert(0 <= island.localIndex and island.localIndex < awakeSet.*.islandSims.count);

    sleepSet.*.setIndex = sleepSetId;
    array.reserve(&sleepSet.*.bodySims, island.bodies.count);
    array.reserve(&sleepSet.*.contactIndices, island.contacts.count);
    array.reserve(&sleepSet.*.jointSims, island.joints.count);

    // move awake bodies to sleeping set
    // this shuffles around bodies in the awake set
    for (0..@intCast(island.bodies.count)) |i| {
        const bodyId = island.bodies.data[i];
        const body = array.get(&world.bodies, bodyId);
        base.assert(body.setIndex == c.b3_awakeSet);
        base.assert(body.islandId == islandId);
        base.assert(body.islandIndex == i);

        // Update the body move event to indicate this body fell asleep
        // It could happen the body is forced asleep before it ever moves.
        if (body.bodyMoveIndex != c.B3_NULL_INDEX) {
            // The move index can be stale on a snapshot restore.
            if (body.bodyMoveIndex < world.bodyMoveEvents.count) {
                const moveEvent = &world.bodyMoveEvents.data[@intCast(body.bodyMoveIndex)];
                if (moveEvent.bodyId.index1 - 1 == bodyId and moveEvent.bodyId.generation == body.generation) {
                    moveEvent.fellAsleep = true;
                }
            }
            body.bodyMoveIndex = c.B3_NULL_INDEX;
        }

        const awakeBodyIndex = body.localIndex;
        const awakeSim = array.get(&awakeSet.*.bodySims, awakeBodyIndex);

        // move body sim to sleep set
        const sleepBodyIndex = sleepSet.*.bodySims.count;
        const sleepBodySim = array.emplace(&sleepSet.*.bodySims);
        copy(sleepBodySim, awakeSim);

        const movedIndex = array.removeSwap(&awakeSet.*.bodySims, awakeBodyIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            // fix local index on moved element
            const movedSim = &awakeSet.*.bodySims.data[@intCast(awakeBodyIndex)];
            const movedId = movedSim.bodyId;
            const movedBody = array.get(&world.bodies, movedId);
            base.assert(movedBody.localIndex == movedIndex);
            movedBody.localIndex = awakeBodyIndex;

            if (movedBody.islandId != islandId) {
                c.b3RefreshBodyContactIndices(world, movedBody);
            }
        }

        // destroy state, no need to clone
        _ = array.removeSwap(&awakeSet.*.bodyStates, awakeBodyIndex);

        body.setIndex = sleepSetId;
        body.localIndex = sleepBodyIndex;

        // Move non-touching contacts to the disabled set.
        // Non-touching contacts may exist between sleeping islands and there is no clear ownership.
        var contactKey = body.headContactKey;
        while (contactKey != c.B3_NULL_INDEX) {
            const contactId = contactKey >> 1;
            const edgeIndex: usize = @intCast(contactKey & 1);

            const contact = array.get(&world.contacts, contactId);

            base.assert(contact.setIndex == c.b3_awakeSet);

            contactKey = contact.edges[edgeIndex].nextKey;

            if (contact.colorIndex != c.B3_NULL_INDEX) {
                // contact is touching and will be moved separately
                base.assert((contact.flags & c.b3_contactTouchingFlag) != 0);
                continue;
            }

            if (edgeIndex == 0) {
                contact.encodedBodySimA = c.B3_NULL_INDEX;
            } else {
                contact.encodedBodySimB = c.B3_NULL_INDEX;
            }

            // the other body may still be awake, it still may go to sleep and then it will be responsible
            // for moving this contact to the disabled set.
            const otherEdgeIndex = edgeIndex ^ 1;
            const otherBodyId = contact.edges[otherEdgeIndex].bodyId;
            const otherBody = array.get(&world.bodies, otherBodyId);
            if (otherBody.setIndex == c.b3_awakeSet) {
                continue;
            }

            const localIndex = contact.localIndex;
            base.assert(awakeSet.*.contactIndices.data[@intCast(localIndex)] == contactId);

            base.assert(contact.manifoldCount == 0);
            base.assert((contact.flags & c.b3_contactTouchingFlag) == 0);

            // Move the non-touching contact to the disabled set.
            contact.setIndex = c.b3_disabledSet;

            // This is mandatory for validation to work correctly
            contact.localIndex = disabledSet.*.contactIndices.count;
            array.push(&disabledSet.*.contactIndices, contact.contactId);

            const movedLocalIndex = array.removeSwap(&awakeSet.*.contactIndices, localIndex);
            if (movedLocalIndex != c.B3_NULL_INDEX) {
                // fix moved element
                const movedContactIndex = awakeSet.*.contactIndices.data[@intCast(localIndex)];
                const movedContact = array.get(&world.contacts, movedContactIndex);
                base.assert(movedContact.localIndex == movedLocalIndex);
                movedContact.localIndex = localIndex;
            }
        }
    }

    // move touching contacts to sleeping set
    // this shuffles contacts in the awake set
    for (0..@intCast(island.contacts.count)) |i| {
        const contactId = island.contacts.data[i].contactId;
        const contact = array.get(&world.contacts, contactId);
        base.assert(contact.setIndex == c.b3_awakeSet);
        base.assert(contact.islandId == islandId);
        base.assert(contact.islandIndex == i);
        const colorIndex = contact.colorIndex;
        base.assert(0 <= colorIndex and colorIndex < c.B3_GRAPH_COLOR_COUNT);

        const color = &world.constraintGraph.colors[@intCast(colorIndex)];

        // Remove bodies from graph coloring associated with this constraint
        if (colorIndex != c.B3_OVERFLOW_INDEX) {
            // might clear a bit for a static body, but this has no effect
            c.b3ClearBit(&color.bodySet, bit(contact.edges[0].bodyId));
            c.b3ClearBit(&color.bodySet, bit(contact.edges[1].bodyId));
        }

        const sleepContactIndex = sleepSet.*.contactIndices.count;
        array.push(&sleepSet.*.contactIndices, contactId);

        const localIndex = contact.localIndex;
        if ((contact.flags & c.b3_simMeshContact) != 0 or colorIndex == c.B3_OVERFLOW_INDEX) {
            const movedLocalIndex = array.removeSwap(&color.contacts, localIndex);
            if (movedLocalIndex != c.B3_NULL_INDEX) {
                // fix moved element
                const movedContactId = color.contacts.data[@intCast(localIndex)].contactId;
                const movedContact = array.get(&world.contacts, movedContactId);
                base.assert(movedContact.localIndex == movedLocalIndex);
                movedContact.localIndex = localIndex;
            }
        } else {
            const movedLocalIndex = array.removeSwap(&color.convexContacts, localIndex);
            if (movedLocalIndex != c.B3_NULL_INDEX) {
                // fix moved element
                const movedContactId = color.convexContacts.data[@intCast(localIndex)];
                const movedContact = array.get(&world.contacts, movedContactId);
                base.assert(movedContact.localIndex == movedLocalIndex);
                movedContact.localIndex = localIndex;
            }
        }

        contact.setIndex = sleepSetId;
        contact.colorIndex = c.B3_NULL_INDEX;
        contact.localIndex = sleepContactIndex;
        contact.encodedBodySimA = c.b3SleepBodySimIndex(contact.encodedBodySimA);
        contact.encodedBodySimB = c.b3SleepBodySimIndex(contact.encodedBodySimB);
    }

    // move joints
    // this shuffles joints in the awake set
    for (0..@intCast(island.joints.count)) |i| {
        const jointId = island.joints.data[i].jointId;
        const joint = array.get(&world.joints, jointId);
        base.assert(joint.setIndex == c.b3_awakeSet);
        base.assert(joint.islandId == islandId);
        base.assert(joint.islandIndex == i);
        const colorIndex = joint.colorIndex;
        const localIndex = joint.localIndex;

        base.assert(0 <= colorIndex and colorIndex < c.B3_GRAPH_COLOR_COUNT);

        const color = &world.constraintGraph.colors[@intCast(colorIndex)];

        const awakeJointSim = array.get(&color.jointSims, localIndex);

        if (colorIndex != c.B3_OVERFLOW_INDEX) {
            // might clear a bit for a static body, but this has no effect
            c.b3ClearBit(&color.bodySet, bit(joint.edges[0].bodyId));
            c.b3ClearBit(&color.bodySet, bit(joint.edges[1].bodyId));
        }

        const sleepJointIndex = sleepSet.*.jointSims.count;
        const sleepJointSim = array.emplace(&sleepSet.*.jointSims);
        copy(sleepJointSim, awakeJointSim);

        const movedIndex = array.removeSwap(&color.jointSims, localIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            // fix moved element
            const movedJointSim = &color.jointSims.data[@intCast(localIndex)];
            const movedId = movedJointSim.jointId;
            const movedJoint = array.get(&world.joints, movedId);
            base.assert(movedJoint.localIndex == movedIndex);
            movedJoint.localIndex = localIndex;
        }

        joint.setIndex = sleepSetId;
        joint.colorIndex = c.B3_NULL_INDEX;
        joint.localIndex = sleepJointIndex;
    }

    // move island struct
    {
        base.assert(island.setIndex == c.b3_awakeSet);

        const islandIndex = island.localIndex;
        const sleepIsland = array.emplace(&sleepSet.*.islandSims);
        sleepIsland.islandId = islandId;

        const movedIslandIndex = array.removeSwap(&awakeSet.*.islandSims, islandIndex);
        if (movedIslandIndex != c.B3_NULL_INDEX) {
            // fix index on moved element
            const movedIslandSim = &awakeSet.*.islandSims.data[@intCast(islandIndex)];
            const movedIslandId = movedIslandSim.islandId;
            const movedIsland = array.get(&world.islands, movedIslandId);
            base.assert(movedIsland.localIndex == movedIslandIndex);
            movedIsland.localIndex = islandIndex;
        }

        island.setIndex = sleepSetId;
        island.localIndex = 0;
    }

    if (world.splitIslandId == islandId) {
        world.splitIslandId = c.B3_NULL_INDEX;
    }

    c.b3ValidateSolverSets(world);
}

/// This is called when joints are created between sets. I want to allow the sets
/// to continue sleeping if both are asleep. Otherwise one set is waked.
/// Islands will get merge when the set is woke.
pub export fn b3MergeSolverSets(world: *c.b3World, setIdA: c_int, setIdB: c_int) void {
    base.assert(setIdA >= c.b3_firstSleepingSet);
    base.assert(setIdB >= c.b3_firstSleepingSet);
    var setId1 = setIdA;
    var setId2 = setIdB;
    var set1 = c.b3GetSolverSet(world, setId1);
    var set2 = c.b3GetSolverSet(world, setId2);

    // Move the fewest number of bodies
    if (set1.*.bodySims.count < set2.*.bodySims.count) {
        std.mem.swap(@TypeOf(set1), &set1, &set2);
        std.mem.swap(c_int, &setId1, &setId2);
    }

    // transfer bodies
    {
        const bodyCount: usize = @intCast(set2.*.bodySims.count);
        for (0..bodyCount) |i| {
            const simSrc = array.get(&set2.*.bodySims, @intCast(i));

            const body = array.get(&world.bodies, simSrc.bodyId);
            base.assert(body.setIndex == setId2);
            body.setIndex = setId1;
            body.localIndex = set1.*.bodySims.count;

            const simDst = array.emplace(&set1.*.bodySims);
            copy(simDst, simSrc);
        }
    }

    // transfer contacts
    {
        const contactCount: usize = @intCast(set2.*.contactIndices.count);
        for (0..contactCount) |i| {
            const contactIndex = set2.*.contactIndices.data[i];
            const contact = array.get(&world.contacts, contactIndex);
            base.assert(contact.setIndex == setId2);
            contact.setIndex = setId1;
            contact.localIndex = set1.*.contactIndices.count;
            array.push(&set1.*.contactIndices, contactIndex);
        }
    }

    // transfer joints
    {
        const jointCount: usize = @intCast(set2.*.jointSims.count);
        for (0..jointCount) |i| {
            const jointSrc = array.get(&set2.*.jointSims, @intCast(i));

            const joint = array.get(&world.joints, jointSrc.jointId);
            base.assert(joint.setIndex == setId2);
            joint.setIndex = setId1;
            joint.localIndex = set1.*.jointSims.count;

            const jointDst = array.emplace(&set1.*.jointSims);
            copy(jointDst, jointSrc);
        }
    }

    // transfer islands
    {
        const islandCount: usize = @intCast(set2.*.islandSims.count);
        for (0..islandCount) |i| {
            const islandSrc = array.get(&set2.*.islandSims, @intCast(i));
            const islandId = islandSrc.islandId;

            const island = array.get(&world.islands, islandId);
            island.setIndex = setId1;
            island.localIndex = set1.*.islandSims.count;

            const islandDst = array.emplace(&set1.*.islandSims);
            copy(islandDst, islandSrc);
        }
    }

    // destroy the merged set
    // Warning: need to be careful not to destroy things that got transferred, like triangle caches.
    b3DestroySolverSet(world, setId2);

    c.b3ValidateSolverSets(world);
}

pub export fn b3TransferBody(world: *c.b3World, targetSet: *c.b3SolverSet, sourceSet: *c.b3SolverSet, body: *c.b3Body) void {
    base.assert(body.headContactKey == c.B3_NULL_INDEX);

    if (targetSet == sourceSet) {
        return;
    }

    const sourceIndex = body.localIndex;
    const sourceSim = array.get(&sourceSet.bodySims, sourceIndex);

    const targetIndex = targetSet.bodySims.count;
    const targetSim = array.emplace(&targetSet.bodySims);
    copy(targetSim, sourceSim);

    // Clear transient body flags
    body.flags &= ~@as(u32, c.b3_bodyTransientFlags);
    targetSim.flags &= ~@as(u32, c.b3_isFast | c.b3_bodyTransientFlags);

    // Remove body sim from solver set that owns it
    const movedIndex = array.removeSwap(&sourceSet.bodySims, sourceIndex);
    if (movedIndex != c.B3_NULL_INDEX) {
        // Fix moved body index
        const movedSim = &sourceSet.bodySims.data[@intCast(sourceIndex)];
        const movedId = movedSim.bodyId;
        const movedBody = array.get(&world.bodies, movedId);
        base.assert(movedBody.localIndex == movedIndex);
        movedBody.localIndex = sourceIndex;
        c.b3RefreshBodyContactIndices(world, movedBody);
    }

    if (sourceSet.setIndex == c.b3_awakeSet) {
        _ = array.removeSwap(&sourceSet.bodyStates, sourceIndex);
    } else if (targetSet.setIndex == c.b3_awakeSet) {
        const state = array.emplace(&targetSet.bodyStates);
        state.* = c.b3_identityBodyState;
        state.flags = body.flags;
    }

    body.setIndex = targetSet.setIndex;
    body.localIndex = targetIndex;
}

pub export fn b3TransferJoint(world: *c.b3World, targetSet: *c.b3SolverSet, sourceSet: *c.b3SolverSet, joint: *c.b3Joint) void {
    if (targetSet == sourceSet) {
        return;
    }

    const localIndex = joint.localIndex;
    const colorIndex = joint.colorIndex;

    // Retrieve source.
    var sourceSim: *c.b3JointSim = undefined;
    if (sourceSet.setIndex == c.b3_awakeSet) {
        base.assert(0 <= colorIndex and colorIndex < c.B3_GRAPH_COLOR_COUNT);
        const color = &world.constraintGraph.colors[@intCast(colorIndex)];

        sourceSim = array.get(&color.jointSims, localIndex);
    } else {
        base.assert(colorIndex == c.B3_NULL_INDEX);
        sourceSim = array.get(&sourceSet.jointSims, localIndex);
    }

    // Create target and copy. Fix joint.
    if (targetSet.setIndex == c.b3_awakeSet) {
        c.b3AddJointToGraph(world, sourceSim, joint);
        joint.setIndex = c.b3_awakeSet;
    } else {
        joint.setIndex = targetSet.setIndex;
        joint.localIndex = targetSet.jointSims.count;
        joint.colorIndex = c.B3_NULL_INDEX;

        const targetSim = array.emplace(&targetSet.jointSims);
        copy(targetSim, sourceSim);
    }

    // Destroy source.
    if (sourceSet.setIndex == c.b3_awakeSet) {
        c.b3RemoveJointFromGraph(world, joint.edges[0].bodyId, joint.edges[1].bodyId, colorIndex, localIndex);
    } else {
        const movedIndex = array.removeSwap(&sourceSet.jointSims, localIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            // fix swapped element
            const movedJointSim = &sourceSet.jointSims.data[@intCast(localIndex)];
            const movedId = movedJointSim.jointId;
            const movedJoint = array.get(&world.joints, movedId);
            movedJoint.localIndex = localIndex;
        }
    }
}
