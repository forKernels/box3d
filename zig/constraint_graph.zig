//! Port of src/constraint_graph.c.
//!
//! Solver using graph coloring. Islands are only used for sleep.
//! High-Performance Physical Simulations on Next-Generation Architecture with Many Cores
//! http://web.eecs.umich.edu/~msmelyan/papers/physsim_onmanycore_itj.pdf
//!
//! Kinematic bodies are colored like static bodies, so many constraints on one kinematic body can share a color and
//! run on different threads. Unlike static bodies they have a body state because constraints need their velocity.
//! This is only safe because every solver store, scalar or SIMD scatter, is skipped for bodies without the dynamic flag.
//! A store to a kinematic body would be a data race and cause cache stalls, even though it writes back the same value.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

const overflow_index = c.B3_OVERFLOW_INDEX;
const dynamic_color_count = c.B3_DYNAMIC_COLOR_COUNT;

/// Debugging: true assigns every constraint to the overflow color (B3_FORCE_OVERFLOW).
const force_overflow = false;

comptime {
    if (c.B3_GRAPH_COLOR_COUNT < 2) @compileError("must have at least two constraint graph colors");
    if (overflow_index != c.B3_GRAPH_COLOR_COUNT - 1) @compileError("bad over flow index");
}

const graph_colors = [c.B3_GRAPH_COLOR_COUNT]c.b3HexColor{
    c.b3_colorRed,       c.b3_colorOrange,      c.b3_colorYellow,         c.b3_colorLimeGreen,       c.b3_colorSpringGreen,
    c.b3_colorAqua,      c.b3_colorDodgerBlue,  c.b3_colorBlueViolet,     c.b3_colorMagenta,         c.b3_colorDeepPink,
    c.b3_colorCrimson,   c.b3_colorCoral,       c.b3_colorGold,           c.b3_colorGreenYellow,     c.b3_colorMediumSeaGreen,
    c.b3_colorTurquoise, c.b3_colorDeepSkyBlue, c.b3_colorCornflowerBlue, c.b3_colorMediumSlateBlue, c.b3_colorMediumOrchid,
    c.b3_colorHotPink,   c.b3_colorTomato,      c.b3_colorKhaki,          c.b3_colorSilver,
};

pub export fn b3GetGraphColor(index: c_int) c.b3HexColor {
    base.assert(0 <= index and index < c.B3_GRAPH_COLOR_COUNT);
    return graph_colors[@intCast(index)];
}

fn bit(id: c_int) u32 {
    return @intCast(id);
}

pub export fn b3CreateGraph(graph: *c.b3ConstraintGraph, bodyCapacity: c_int) void {
    graph.* = .{};

    const capacity = c.b3MaxInt(bodyCapacity, 8);

    // Initialize graph color bit set.
    // No bitset for overflow color.
    for (graph.colors[0..overflow_index]) |*color| {
        color.bodySet = c.b3CreateBitSet(@intCast(capacity));
        c.b3SetBitCountAndClear(&color.bodySet, @intCast(capacity));
    }
}

pub export fn b3DestroyGraph(graph: *c.b3ConstraintGraph) void {
    for (&graph.colors, 0..) |*color, i| {
        // The bit set should never be used on the overflow color
        base.assert(i != overflow_index or color.bodySet.bits == null);

        c.b3DestroyBitSet(&color.bodySet);

        array.destroy(&color.convexContacts);
        array.destroy(&color.contacts);
        array.destroy(&color.jointSims);
    }
}

/// The color for a constraint between bodies A and B, claiming their bits in it;
/// the overflow color when every eligible color already holds one of them.
fn assignColor(graph: *c.b3ConstraintGraph, bodyIdA: c_int, bodyIdB: c_int, typeA: c.b3BodyType, typeB: c.b3BodyType) c_int {
    base.assert(typeA == c.b3_dynamicBody or typeB == c.b3_dynamicBody);

    if (force_overflow) return overflow_index;

    if (typeA == c.b3_dynamicBody and typeB == c.b3_dynamicBody) {
        // Dynamic constraint colors cannot encroach on colors reserved for static constraints
        var i: c_int = 0;
        while (i < dynamic_color_count) : (i += 1) {
            const color = &graph.colors[@intCast(i)];
            if (c.b3GetBit(&color.bodySet, bit(bodyIdA)) or c.b3GetBit(&color.bodySet, bit(bodyIdB))) {
                continue;
            }

            c.b3SetBitGrow(&color.bodySet, bit(bodyIdA));
            c.b3SetBitGrow(&color.bodySet, bit(bodyIdB));
            return i;
        }
    } else if (typeA == c.b3_dynamicBody) {
        // Static constraint colors build from the end to get higher priority than dyn-dyn constraints
        var i: c_int = overflow_index - 1;
        while (i >= 1) : (i -= 1) {
            const color = &graph.colors[@intCast(i)];
            if (c.b3GetBit(&color.bodySet, bit(bodyIdA))) {
                continue;
            }

            c.b3SetBitGrow(&color.bodySet, bit(bodyIdA));
            return i;
        }
    } else if (typeB == c.b3_dynamicBody) {
        // Static constraint colors build from the end to get higher priority than dyn-dyn constraints
        var i: c_int = overflow_index - 1;
        while (i >= 1) : (i -= 1) {
            const color = &graph.colors[@intCast(i)];
            if (c.b3GetBit(&color.bodySet, bit(bodyIdB))) {
                continue;
            }

            c.b3SetBitGrow(&color.bodySet, bit(bodyIdB));
            return i;
        }
    }

    return overflow_index;
}

/// Contacts are always created as non-touching. They get cloned into the constraint
/// graph once they are found to be touching.
pub export fn b3AddContactToGraph(world: *c.b3World, contact: *c.b3Contact) void {
    base.assert(contact.manifoldCount > 0);
    base.assert(contact.flags & c.b3_contactTouchingFlag != 0);

    const graph = &world.constraintGraph;

    const bodyIdA = contact.edges[0].bodyId;
    const bodyIdB = contact.edges[1].bodyId;
    const bodyA = array.get(&world.bodies, bodyIdA);
    const bodyB = array.get(&world.bodies, bodyIdB);

    // The C spells this out inline; it is the same search as the joints'.
    const colorIndex = assignColor(graph, bodyIdA, bodyIdB, bodyA.type, bodyB.type);

    const isScalar = (contact.flags & c.b3_simMeshContact) != 0 or colorIndex == overflow_index;

    const color = &graph.colors[@intCast(colorIndex)];
    contact.colorIndex = colorIndex;
    contact.localIndex = if (isScalar) color.contacts.count else color.convexContacts.count;
    contact.encodedBodySimA = c.b3EncodeBodySimIndex(bodyA);
    contact.encodedBodySimB = c.b3EncodeBodySimIndex(bodyB);

    if (isScalar) {
        base.assert(contact.manifoldCount <= c.B3_MAX_MANIFOLDS);
        array.push(&color.contacts, .{
            .contactId = contact.contactId,
            .manifoldStart = 0,
            .manifoldCount = @intCast(contact.manifoldCount),
        });
    } else {
        array.push(&color.convexContacts, contact.contactId);
    }
}

pub export fn b3RemoveContactFromGraph(world: *c.b3World, bodyIdA: c_int, bodyIdB: c_int, colorIndex: c_int, localIndex: c_int, meshContact: bool) void {
    const graph = &world.constraintGraph;

    base.assert(0 <= colorIndex and colorIndex < c.B3_GRAPH_COLOR_COUNT);
    const color = &graph.colors[@intCast(colorIndex)];

    if (colorIndex != overflow_index) {
        // This might clear a bit for a static body, but this has no effect
        c.b3ClearBit(&color.bodySet, bit(bodyIdA));
        c.b3ClearBit(&color.bodySet, bit(bodyIdB));
    }

    if (meshContact or colorIndex == overflow_index) {
        const movedIndex = array.removeSwap(&color.contacts, localIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            // Fix index on swapped contact
            const movedContactId = color.contacts.data[@intCast(localIndex)].contactId;
            const movedContact = array.get(&world.contacts, movedContactId);
            base.assert(movedContact.setIndex == c.b3_awakeSet);
            base.assert(movedContact.colorIndex == colorIndex);
            base.assert(movedContact.localIndex == movedIndex);
            movedContact.localIndex = localIndex;
        }
    } else {
        const movedIndex = array.removeSwap(&color.convexContacts, localIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            // Fix index on swapped contact
            const movedContactId = color.convexContacts.data[@intCast(localIndex)];
            const movedContact = array.get(&world.contacts, movedContactId);
            base.assert(movedContact.setIndex == c.b3_awakeSet);
            base.assert(movedContact.colorIndex == colorIndex);
            base.assert(movedContact.localIndex == movedIndex);
            base.assert(movedContact.flags & c.b3_simMeshContact == 0);
            movedContact.localIndex = localIndex;
        }
    }
}

pub export fn b3CreateJointInGraph(world: *c.b3World, joint: *c.b3Joint) *c.b3JointSim {
    const graph = &world.constraintGraph;

    const bodyIdA = joint.edges[0].bodyId;
    const bodyIdB = joint.edges[1].bodyId;
    const bodyA = array.get(&world.bodies, bodyIdA);
    const bodyB = array.get(&world.bodies, bodyIdB);

    const colorIndex = assignColor(graph, bodyIdA, bodyIdB, bodyA.type, bodyB.type);

    const jointSims = &graph.colors[@intCast(colorIndex)].jointSims;
    const jointSim = array.emplace(jointSims);
    @memset(std.mem.asBytes(jointSim), 0);

    joint.colorIndex = colorIndex;
    joint.localIndex = jointSims.count - 1;
    return jointSim;
}

pub export fn b3AddJointToGraph(world: *c.b3World, jointSim: *c.b3JointSim, joint: *c.b3Joint) void {
    const jointDst = b3CreateJointInGraph(world, joint);
    @memcpy(std.mem.asBytes(jointDst), std.mem.asBytes(jointSim));
}

pub export fn b3RemoveJointFromGraph(world: *c.b3World, bodyIdA: c_int, bodyIdB: c_int, colorIndex: c_int, localIndex: c_int) void {
    const graph = &world.constraintGraph;

    base.assert(0 <= colorIndex and colorIndex < c.B3_GRAPH_COLOR_COUNT);
    const color = &graph.colors[@intCast(colorIndex)];

    if (colorIndex != overflow_index) {
        // May clear static bodies, no effect
        c.b3ClearBit(&color.bodySet, bit(bodyIdA));
        c.b3ClearBit(&color.bodySet, bit(bodyIdB));
    }

    const movedIndex = array.removeSwap(&color.jointSims, localIndex);
    if (movedIndex != c.B3_NULL_INDEX) {
        // Fix moved joint
        const movedJointSim = &color.jointSims.data[@intCast(localIndex)];
        const movedId = movedJointSim.jointId;
        const movedJoint = array.get(&world.joints, movedId);
        base.assert(movedJoint.setIndex == c.b3_awakeSet);
        base.assert(movedJoint.colorIndex == colorIndex);
        base.assert(movedJoint.localIndex == movedIndex);
        movedJoint.localIndex = localIndex;
    }
}
