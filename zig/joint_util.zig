//! What the joint ports share: the shape every b3Prepare/WarmStart/Solve*Joint
//! opens and closes with, and the B3_CHECK_INPUT / B3_REC macros of the setters.
//! The only float math here is the exact b3Atan2 family at the end.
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

/// B3_REC_CREATE(world, Name, id, args...): a create op and the id it returned.
pub fn recCreate(world: *c.b3World, comptime name: []const u8, id: anytype, args: anytype) void {
    if (world.recording == null) return;
    const Args = @field(c, "b3RecArgs_" ++ name);
    const names = @typeInfo(Args).@"struct".field_names;
    comptime std.debug.assert(names.len == args.len);
    var recArgs = std.mem.zeroes(Args);
    inline for (names, 0..) |field, i| @field(recArgs, field) = args[i];
    @field(c, "b3RecWriteRet_" ++ name)(world.recording, &recArgs, id);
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

// base.c's b3Atan2 is mistranslated: translate-c prints the float literals in
// inline function bodies to six decimals (0.024840285f became 0.02484), so it
// is not the C's arithmetic. b3GetTwistAngle, b3GetSwingAngle and b3GetQuatAngle call it.
// These copy include/box3d/math_functions.h with its literals intact.

/// b3Atan2.
pub fn atan2(y: f32, x: f32) f32 {
    // Added check for (0,0) to match atan2f and avoid NaN
    if (x == 0.0 and y == 0.0) {
        return 0.0;
    }

    const ax = c.b3AbsFloat(x);
    const ay = c.b3AbsFloat(y);
    const mx = c.b3MaxFloat(ay, ax);
    const mn = c.b3MinFloat(ay, ax);
    const a = mn / mx;

    // Minimax polynomial approximation to atan(a) on [0,1]
    const s = a * a;
    const C = s * a;
    const q = s * s;
    var r: f32 = 0.024840285 * q + 0.18681418;
    const t: f32 = -0.094097948 * q - 0.33213072;
    r = r * s + t;
    r = r * C + a;

    // Map to full circle
    if (ay > ax) {
        r = 1.57079637 - r;
    }

    if (x < 0) {
        r = 3.14159274 - r;
    }

    if (y < 0) {
        r = -r;
    }

    return r;
}

/// b3GetTwistAngle.
pub fn twistAngle(q: c.b3Quat) f32 {
    // Account for polarity to keep the twist angle in range.
    // This is simpler than asking the user to check polarity or unwinding.
    var twist = if (q.s < 0.0) atan2(-q.v.z, -q.s) else atan2(q.v.z, q.s);
    twist *= 2.0;
    base.assert(-c.B3_PI <= twist and twist <= c.B3_PI);
    return twist;
}

/// b3GetSwingAngle.
pub fn swingAngle(q: c.b3Quat) f32 {
    // Polarity should not matter because all terms are squared.
    const x = @sqrt(q.v.z * q.v.z + q.s * q.s);
    const y = @sqrt(q.v.x * q.v.x + q.v.y * q.v.y);
    const swing = 2.0 * atan2(y, x);
    base.assert(0.0 <= swing and swing <= c.B3_PI);
    return swing;
}

/// b3GetQuatAngle.
pub fn quatAngle(q: c.b3Quat) f32 {
    const length = @sqrt(q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z);
    return 2.0 * atan2(length, q.s);
}
