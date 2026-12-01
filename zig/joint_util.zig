//! What the joint ports share: the shape every b3Prepare/WarmStart/Solve*Joint
//! opens and closes with, and the B3_CHECK_INPUT / B3_REC macros of the setters.
//! No float math lives here, so no joint's operation order depends on it.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

/// B3_CHECK_INPUT: log and fail when `ok` is false; the caller returns.
/// `condition` is the C's stringified condition, `func` its __func__.
pub fn checkInput(ok: bool, comptime condition: [:0]const u8, comptime func: [:0]const u8) bool {
    if (!ok) {
        c.b3Log("invalid input: %s in %s\n", condition.ptr, func.ptr);
        base.assert(false);
    }
    return ok;
}

/// B3_REC(world, Name, args...): a void op into the world's recording, if any.
/// The args fill b3RecArgs_<Name> in field order, as the C initializer list does.
pub fn rec(world: *c.b3World, comptime name: []const u8, args: anytype) void {
    if (world.recording == null) return;
    const Args = @field(c, "b3RecArgs_" ++ name);
    const names = @typeInfo(Args).@"struct".field_names;
    comptime std.debug.assert(names.len == args.len);
    var recArgs = std.mem.zeroes(Args);
    inline for (names, 0..) |field, i| @field(recArgs, field) = args[i];
    @field(c, "b3RecWrite_" ++ name)(world.recording, &recArgs);
}

/// The type-checked joint sim the b3*Joint_* setters and getters work on.
pub fn sim(jointId: c.b3JointId, jointType: c.b3JointType) *c.b3JointSim {
    return c.b3GetJointSimCheckType(jointId, jointType);
}

/// The body lookup every b3Prepare*Joint opens with.
pub const Bodies = struct {
    bodyA: *c.b3Body,
    bodyB: *c.b3Body,
    simA: *c.b3BodySim,
    simB: *c.b3BodySim,
    /// The body's index in the awake states, or B3_NULL_INDEX if it is not awake
    /// (the solver then gives it a static dummy state).
    indexA: c_int,
    indexB: c_int,
};

pub fn prepareBodies(world: *c.b3World, joint: *const c.b3JointSim) Bodies {
    const bodyA = array.get(&world.bodies, joint.bodyIdA);
    const bodyB = array.get(&world.bodies, joint.bodyIdB);

    base.assert(bodyA.setIndex == c.b3_awakeSet or bodyB.setIndex == c.b3_awakeSet);
    const setA: *c.b3SolverSet = c.b3GetFixedSolverSet(world, bodyA.setIndex);
    const setB: *c.b3SolverSet = c.b3GetFixedSolverSet(world, bodyB.setIndex);

    const localIndexA = bodyA.localIndex;
    const localIndexB = bodyB.localIndex;

    return .{
        .bodyA = bodyA,
        .bodyB = bodyB,
        .simA = array.get(&setA.bodySims, localIndexA),
        .simB = array.get(&setB.bodySims, localIndexB),
        .indexA = if (bodyA.setIndex == c.b3_awakeSet) localIndexA else c.B3_NULL_INDEX,
        .indexB = if (bodyB.setIndex == c.b3_awakeSet) localIndexB else c.B3_NULL_INDEX,
    };
}

/// The solver state for a body index, or `dummy` (b3_identityBodyState) for a static body.
pub fn state(context: *c.b3StepContext, index: c_int, dummy: *c.b3BodyState) *c.b3BodyState {
    if (index == c.B3_NULL_INDEX) return dummy;
    const states: [*]c.b3BodyState = context.states;
    return &states[@intCast(index)];
}

fn isDynamic(s: *const c.b3BodyState) bool {
    return s.flags & @as(u32, c.b3_dynamicFlag) != 0;
}

/// Writes solved velocities back; only dynamic bodies move.
pub fn storeVelocity(s: *c.b3BodyState, v: c.b3Vec3, w: c.b3Vec3) void {
    if (isDynamic(s)) {
        s.linearVelocity = v;
        s.angularVelocity = w;
    }
}

pub fn storeAngularVelocity(s: *c.b3BodyState, w: c.b3Vec3) void {
    if (isDynamic(s)) s.angularVelocity = w;
}

pub fn storeLinearVelocity(s: *c.b3BodyState, v: c.b3Vec3) void {
    if (isDynamic(s)) s.linearVelocity = v;
}

/// B3_LINEAR_SLOP. constants.h's macro calls b3GetLengthUnitsPerMeter(), so
/// translate-c cannot make it a const.
pub fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

/// B3_HUGE, for the same reason; its scale follows BOX3D_DOUBLE_PRECISION as constants.h does.
pub fn huge() f32 {
    return (if (@hasDecl(c, "BOX3D_DOUBLE_PRECISION")) 1.0e9 else 1.0e5) * c.b3GetLengthUnitsPerMeter();
}
