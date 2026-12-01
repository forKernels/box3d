//! Port of src/joint.c: the public b3Joint_* API, joint creation and
//! destruction, and the dispatch over joint types.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const util = @import("joint_util.zig");
const c = base.c;

fn defaultJointDef() c.b3JointDef {
    var def = std.mem.zeroes(c.b3JointDef);
    def.localFrameA.q = c.b3Quat_identity;
    def.localFrameB.q = c.b3Quat_identity;
    def.forceThreshold = c.FLT_MAX;
    def.torqueThreshold = c.FLT_MAX;
    def.constraintHertz = 60.0;
    def.constraintDampingRatio = 2.0;
    def.drawScale = c.b3GetLengthUnitsPerMeter();
    def.internalValue = c.B3_SECRET_COOKIE;
    return def;
}

pub export fn b3DefaultMotionLockJointDef() c.b3MotionLockJointDef {
    var def = std.mem.zeroes(c.b3MotionLockJointDef);
    def.base = defaultJointDef();
    return def;
}

pub export fn b3DefaultParallelJointDef() c.b3ParallelJointDef {
    var def = std.mem.zeroes(c.b3ParallelJointDef);
    def.base = defaultJointDef();
    def.hertz = 1.0;
    def.dampingRatio = 1.0;
    def.maxTorque = c.FLT_MAX;
    return def;
}

pub export fn b3DefaultDistanceJointDef() c.b3DistanceJointDef {
    var def = std.mem.zeroes(c.b3DistanceJointDef);
    def.base = defaultJointDef();
    def.lowerSpringForce = -c.FLT_MAX;
    def.upperSpringForce = c.FLT_MAX;
    def.length = 1.0;
    def.maxLength = util.huge();
    return def;
}

pub export fn b3DefaultMotorJointDef() c.b3MotorJointDef {
    var def = std.mem.zeroes(c.b3MotorJointDef);
    def.base = defaultJointDef();
    return def;
}

pub export fn b3DefaultMoverJointDef() c.b3MoverJointDef {
    var def = std.mem.zeroes(c.b3MoverJointDef);
    def.base = defaultJointDef();
    return def;
}

pub export fn b3DefaultPogoJointDef() c.b3PogoJointDef {
    var def = std.mem.zeroes(c.b3PogoJointDef);
    def.base = defaultJointDef();
    def.normal = c.b3Vec3_axisY;
    return def;
}

pub export fn b3DefaultTireJointDef() c.b3TireJointDef {
    var def = std.mem.zeroes(c.b3TireJointDef);
    def.base = defaultJointDef();
    def.normal = c.b3Vec3_axisY;
    def.radius = 0.5 * c.b3GetLengthUnitsPerMeter();
    def.maxSuspensionLength = 0.1 * c.b3GetLengthUnitsPerMeter();
    def.restLength = def.maxSuspensionLength;
    def.suspensionHertz = 2.0;
    def.suspensionDampingRatio = 0.5;
    def.bumpDampingRatio = 0.5;
    def.maxSuspensionForce = c.FLT_MAX;
    def.bumpStopDampingRatio = 1.0;
    def.lateralFriction = 0.8;
    def.rollingFriction = 0.8;
    def.rollingResistance = 0.02;
    return def;
}

pub export fn b3DefaultFilterJointDef() c.b3FilterJointDef {
    var def = std.mem.zeroes(c.b3FilterJointDef);
    def.base = defaultJointDef();
    return def;
}

pub export fn b3DefaultPrismaticJointDef() c.b3PrismaticJointDef {
    var def = std.mem.zeroes(c.b3PrismaticJointDef);
    def.base = defaultJointDef();
    return def;
}

pub export fn b3DefaultRevoluteJointDef() c.b3RevoluteJointDef {
    var def = std.mem.zeroes(c.b3RevoluteJointDef);
    def.base = defaultJointDef();
    def.maxSpringTorque = c.FLT_MAX;
    return def;
}

pub export fn b3DefaultSphericalJointDef() c.b3SphericalJointDef {
    var def = std.mem.zeroes(c.b3SphericalJointDef);
    def.base = defaultJointDef();
    def.targetRotation = c.b3Quat_identity;
    return def;
}

pub export fn b3DefaultWeldJointDef() c.b3WeldJointDef {
    var def = std.mem.zeroes(c.b3WeldJointDef);
    def.base = defaultJointDef();
    return def;
}

pub export fn b3DefaultWheelJointDef() c.b3WheelJointDef {
    var def = std.mem.zeroes(c.b3WheelJointDef);
    def.base = defaultJointDef();
    def.enableSuspensionSpring = true;
    def.suspensionHertz = 1.0;
    def.suspensionDampingRatio = 0.7;
    def.steeringHertz = 1.0;
    def.steeringDampingRatio = 0.7;
    return def;
}

pub export fn b3DefaultExplosionDef() c.b3ExplosionDef {
    var def = std.mem.zeroes(c.b3ExplosionDef);
    def.maskBits = c.B3_DEFAULT_MASK_BITS;
    return def;
}

pub export fn b3GetJointFullId(world: *c.b3World, jointId: c.b3JointId) *c.b3Joint {
    const id = jointId.index1 - 1;
    const joint = array.get(&world.joints, id);
    base.assert(joint.jointId == id and joint.generation == jointId.generation);
    return joint;
}

pub export fn b3GetJointSim(world: *c.b3World, joint: *c.b3Joint) *c.b3JointSim {
    if (joint.setIndex == c.b3_awakeSet) {
        base.assert(0 <= joint.colorIndex and joint.colorIndex < c.B3_GRAPH_COLOR_COUNT);
        const color = &world.constraintGraph.colors[@intCast(joint.colorIndex)];
        return array.get(&color.jointSims, joint.localIndex);
    }

    const set: *c.b3SolverSet = c.b3GetSolverSet(world, joint.setIndex);
    return array.get(&set.jointSims, joint.localIndex);
}

pub export fn b3GetJointSimCheckType(jointId: c.b3JointId, jointType: c.b3JointType) *c.b3JointSim {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    base.assert(joint.type == jointType);
    const jointSim = b3GetJointSim(world, joint);
    base.assert(jointSim.type == jointType);
    return jointSim;
}

fn destroyContactsBetweenBodies(world: *c.b3World, bodyA: *c.b3Body, bodyB: *c.b3Body) void {
    var contactKey: c_int = undefined;
    var otherBodyId: c_int = undefined;

    // use the smaller of the two contact lists
    if (bodyA.contactCount < bodyB.contactCount) {
        contactKey = bodyA.headContactKey;
        otherBodyId = bodyB.id;
    } else {
        contactKey = bodyB.headContactKey;
        otherBodyId = bodyA.id;
    }

    // no need to wake bodies when a joint removes collision between them
    const wakeBodies = false;

    // destroy the contacts
    while (contactKey != c.B3_NULL_INDEX) {
        const contactId = contactKey >> 1;
        const edgeIndex = contactKey & 1;

        const contact = array.get(&world.contacts, contactId);
        contactKey = contact.edges[@intCast(edgeIndex)].nextKey;

        const otherEdgeIndex = edgeIndex ^ 1;
        if (contact.edges[@intCast(otherEdgeIndex)].bodyId == otherBodyId) {
            // Careful, this removes the contact from the current doubly linked list
            c.b3DestroyContact(world, contact, wakeBodies);
        }
    }

    c.b3ValidateSolverSets(world);
}

fn isValidJointDef(def: *const c.b3JointDef) bool {
    return c.b3IsValidTransform(def.localFrameA) and c.b3IsValidTransform(def.localFrameB) and
        c.b3IsValidFloat(def.forceThreshold) and def.forceThreshold >= 0.0 and
        c.b3IsValidFloat(def.torqueThreshold) and def.torqueThreshold >= 0.0 and
        c.b3IsValidFloat(def.constraintHertz) and def.constraintHertz >= 0.0 and
        c.b3IsValidFloat(def.constraintDampingRatio) and def.constraintDampingRatio >= 0.0 and
        c.b3IsValidFloat(def.drawScale);
}

const JointPair = struct {
    joint: *c.b3Joint,
    jointSim: *c.b3JointSim,
};

/// memset( jointSim, 0, sizeof( b3JointSim ) ): padding included.
fn zeroJointSim(jointSim: *c.b3JointSim) void {
    @memset(std.mem.asBytes(jointSim), 0);
}

fn createJoint(world: *c.b3World, def: *const c.b3JointDef, jointType: c.b3JointType) JointPair {
    base.assert(c.b3IsValidTransform(def.localFrameA));
    base.assert(c.b3IsValidTransform(def.localFrameB));
    base.assert(world.worldId == def.bodyIdA.world0);
    base.assert(world.worldId == def.bodyIdB.world0);
    base.assert((def.bodyIdA.index1 == def.bodyIdB.index1 and def.bodyIdA.world0 == def.bodyIdB.world0 and def.bodyIdA.generation == def.bodyIdB.generation) == false);

    const bodyA: *c.b3Body = c.b3GetBodyFullId(world, def.bodyIdA);
    const bodyB: *c.b3Body = c.b3GetBodyFullId(world, def.bodyIdB);

    // If the joint prevents collisions, then destroy all contacts between attached bodies.
    // Do this first so world arrays are not disturbed in the following code.
    if (def.collideConnected == false) {
        destroyContactsBetweenBodies(world, bodyA, bodyB);
    }

    const bodyIdA = bodyA.id;
    const bodyIdB = bodyB.id;
    const maxSetIndex = c.b3MaxInt(bodyA.setIndex, bodyB.setIndex);

    // Create joint id and joint
    const jointId = c.b3AllocId(&world.jointIdPool);
    if (jointId == world.joints.count) {
        array.push(&world.joints, std.mem.zeroes(c.b3Joint));
    }

    const joint = array.get(&world.joints, jointId);
    joint.jointId = jointId;
    joint.userData = def.userData;
    joint.generation +%= 1;
    joint.setIndex = c.B3_NULL_INDEX;
    joint.colorIndex = c.B3_NULL_INDEX;
    joint.localIndex = c.B3_NULL_INDEX;
    joint.islandId = c.B3_NULL_INDEX;
    joint.islandIndex = c.B3_NULL_INDEX;
    joint.drawScale = def.drawScale;
    joint.type = jointType;
    joint.collideConnected = def.collideConnected;

    // Doubly linked list on bodyA
    joint.edges[0].bodyId = bodyIdA;
    joint.edges[0].prevKey = c.B3_NULL_INDEX;
    joint.edges[0].nextKey = bodyA.headJointKey;

    const keyA = (jointId << 1) | 0;
    if (bodyA.headJointKey != c.B3_NULL_INDEX) {
        const jointA = array.get(&world.joints, bodyA.headJointKey >> 1);
        const edgeA = &jointA.edges[@intCast(bodyA.headJointKey & 1)];
        edgeA.prevKey = keyA;
    }
    bodyA.headJointKey = keyA;
    bodyA.jointCount += 1;

    // Doubly linked list on bodyB
    joint.edges[1].bodyId = bodyIdB;
    joint.edges[1].prevKey = c.B3_NULL_INDEX;
    joint.edges[1].nextKey = bodyB.headJointKey;

    const keyB = (jointId << 1) | 1;
    if (bodyB.headJointKey != c.B3_NULL_INDEX) {
        const jointB = array.get(&world.joints, bodyB.headJointKey >> 1);
        const edgeB = &jointB.edges[@intCast(bodyB.headJointKey & 1)];
        edgeB.prevKey = keyB;
    }
    bodyB.headJointKey = keyB;
    bodyB.jointCount += 1;

    var jointSim: *c.b3JointSim = undefined;

    if (bodyA.setIndex == c.b3_disabledSet or bodyB.setIndex == c.b3_disabledSet) {
        // if either body is disabled, create in disabled set
        const set: *c.b3SolverSet = c.b3GetSolverSet(world, c.b3_disabledSet);
        joint.setIndex = c.b3_disabledSet;
        joint.localIndex = set.jointSims.count;

        jointSim = array.emplace(&set.jointSims);
        zeroJointSim(jointSim);

        jointSim.jointId = jointId;
        jointSim.bodyIdA = bodyIdA;
        jointSim.bodyIdB = bodyIdB;
    } else if (bodyA.type != c.b3_dynamicBody and bodyB.type != c.b3_dynamicBody) {
        // joint is not attached to a dynamic body
        const set: *c.b3SolverSet = c.b3GetSolverSet(world, c.b3_staticSet);
        joint.setIndex = c.b3_staticSet;
        joint.localIndex = set.jointSims.count;

        jointSim = array.emplace(&set.jointSims);
        zeroJointSim(jointSim);

        jointSim.jointId = jointId;
        jointSim.bodyIdA = bodyIdA;
        jointSim.bodyIdB = bodyIdB;
    } else if (bodyA.setIndex == c.b3_awakeSet or bodyB.setIndex == c.b3_awakeSet) {
        // if either body is sleeping, wake it
        if (maxSetIndex >= c.b3_firstSleepingSet) {
            c.b3WakeSolverSet(world, maxSetIndex);
        }

        joint.setIndex = c.b3_awakeSet;

        jointSim = c.b3CreateJointInGraph(world, joint);
        jointSim.jointId = jointId;
        jointSim.bodyIdA = bodyIdA;
        jointSim.bodyIdB = bodyIdB;
    } else {
        // joint connected between sleeping and/or static bodies
        base.assert(bodyA.setIndex >= c.b3_firstSleepingSet or bodyB.setIndex >= c.b3_firstSleepingSet);
        base.assert(bodyA.setIndex != c.b3_staticSet or bodyB.setIndex != c.b3_staticSet);

        // joint should go into the sleeping set (not static set)
        var setIndex = maxSetIndex;

        const set: *c.b3SolverSet = c.b3GetSolverSet(world, setIndex);
        joint.setIndex = setIndex;
        joint.localIndex = set.jointSims.count;

        jointSim = array.emplace(&set.jointSims);
        zeroJointSim(jointSim);

        jointSim.jointId = jointId;
        jointSim.bodyIdA = bodyIdA;
        jointSim.bodyIdB = bodyIdB;

        if (bodyA.setIndex != bodyB.setIndex and bodyA.setIndex >= c.b3_firstSleepingSet and
            bodyB.setIndex >= c.b3_firstSleepingSet)
        {
            // merge sleeping sets
            c.b3MergeSolverSets(world, bodyA.setIndex, bodyB.setIndex);
            base.assert(bodyA.setIndex == bodyB.setIndex);

            // fix potentially invalid set index
            setIndex = bodyA.setIndex;

            const mergedSet: *c.b3SolverSet = c.b3GetSolverSet(world, setIndex);

            // Careful! The joint sim pointer was orphaned by the set merge.
            jointSim = array.get(&mergedSet.jointSims, joint.localIndex);
        }

        base.assert(joint.setIndex == setIndex);
    }

    jointSim.localFrameA = def.localFrameA;
    jointSim.localFrameB = def.localFrameB;
    jointSim.type = jointType;
    jointSim.constraintHertz = def.constraintHertz;
    jointSim.constraintDampingRatio = def.constraintDampingRatio;
    jointSim.constraintSoftness = .{
        .biasRate = 0.0,
        .massScale = 1.0,
        .impulseScale = 0.0,
    };

    base.assert(c.b3IsValidFloat(def.forceThreshold) and def.forceThreshold >= 0.0);
    base.assert(c.b3IsValidFloat(def.torqueThreshold) and def.torqueThreshold >= 0.0);

    jointSim.forceThreshold = def.forceThreshold;
    jointSim.torqueThreshold = def.torqueThreshold;

    base.assert(jointSim.jointId == jointId);
    base.assert(jointSim.bodyIdA == bodyIdA);
    base.assert(jointSim.bodyIdB == bodyIdB);

    if (joint.setIndex > c.b3_disabledSet) {
        // Add edge to island graph
        c.b3LinkJoint(world, joint);
    }

    c.b3ValidateSolverSets(world);

    return .{ .joint = joint, .jointSim = jointSim };
}

pub export fn b3Joint_SetConstraintTuning(jointId: c.b3JointId, hertz: f32, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "JointSetConstraintTuning", .{ jointId, hertz, dampingRatio });
    const joint = b3GetJointFullId(world, jointId);
    const sim = b3GetJointSim(world, joint);
    sim.constraintHertz = hertz;
    sim.constraintDampingRatio = dampingRatio;
}

pub export fn b3Joint_GetConstraintTuning(jointId: c.b3JointId, hertz: *f32, dampingRatio: *f32) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    const sim = b3GetJointSim(world, joint);
    hertz.* = sim.constraintHertz;
    dampingRatio.* = sim.constraintDampingRatio;
}

pub export fn b3Joint_SetForceThreshold(jointId: c.b3JointId, threshold: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(threshold) and threshold >= 0.0, "b3IsValidFloat( threshold ) && threshold >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "JointSetForceThreshold", .{ jointId, threshold });
    const joint = b3GetJointFullId(world, jointId);
    b3GetJointSim(world, joint).forceThreshold = threshold;
}

pub export fn b3Joint_GetForceThreshold(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return b3GetJointSim(world, joint).forceThreshold;
}

pub export fn b3Joint_SetTorqueThreshold(jointId: c.b3JointId, threshold: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(threshold) and threshold >= 0.0, "b3IsValidFloat( threshold ) && threshold >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "JointSetTorqueThreshold", .{ jointId, threshold });
    const joint = b3GetJointFullId(world, jointId);
    b3GetJointSim(world, joint).torqueThreshold = threshold;
}

pub export fn b3Joint_GetTorqueThreshold(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return b3GetJointSim(world, joint).torqueThreshold;
}

/// The (b3JointId){ 0 } every create returns on bad input.
const null_joint = c.b3JointId{};

/// b3GetUnlockedWorldFromId, which is NULL while the world is locked.
fn unlockedWorld(worldId: c.b3WorldId) ?*c.b3World {
    return c.b3GetUnlockedWorldFromId(worldId);
}

/// b3JointId jointId = { joint->jointId + 1, world->worldId, pair.joint->generation };
fn makeJointId(world: *c.b3World, pair: JointPair) c.b3JointId {
    return .{ .index1 = pair.jointSim.jointId + 1, .world0 = world.worldId, .generation = pair.joint.generation };
}

pub export fn b3CreateDistanceJoint(worldId: c.b3WorldId, def: *const c.b3DistanceJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.length) and def.length > 0.0, "b3IsValidFloat( def->length ) && def->length > 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.hertz), "b3IsValidFloat( def->hertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.dampingRatio), "b3IsValidFloat( def->dampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.minLength), "b3IsValidFloat( def->minLength )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxLength), "b3IsValidFloat( def->maxLength )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxMotorForce), "b3IsValidFloat( def->maxMotorForce )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.motorSpeed), "b3IsValidFloat( def->motorSpeed )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lowerSpringForce), "b3IsValidFloat( def->lowerSpringForce )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.upperSpringForce), "b3IsValidFloat( def->upperSpringForce )", f)) return null_joint;
    if (!util.checkInput(def.lowerSpringForce <= def.upperSpringForce, "def->lowerSpringForce <= def->upperSpringForce", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_distanceJoint);

    const joint = &pair.jointSim.unnamed_0.distanceJoint;
    joint.* = std.mem.zeroes(c.b3DistanceJoint);
    joint.length = c.b3MaxFloat(def.length, util.linearSlop());
    joint.hertz = def.hertz;
    joint.dampingRatio = def.dampingRatio;
    joint.lowerSpringForce = def.lowerSpringForce;
    joint.upperSpringForce = def.upperSpringForce;
    joint.minLength = c.b3MaxFloat(def.minLength, util.linearSlop());
    joint.maxLength = c.b3MaxFloat(def.minLength, def.maxLength);
    joint.maxMotorForce = def.maxMotorForce;
    joint.motorSpeed = def.motorSpeed;
    joint.enableSpring = def.enableSpring;
    joint.enableLimit = def.enableLimit;
    joint.enableMotor = def.enableMotor;
    joint.impulse = 0.0;
    joint.lowerImpulse = 0.0;
    joint.upperImpulse = 0.0;
    joint.motorImpulse = 0.0;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateDistanceJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateMotorJoint(worldId: c.b3WorldId, def: *const c.b3MotorJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidVec3(def.linearVelocity), "b3IsValidVec3( def->linearVelocity )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxVelocityForce), "b3IsValidFloat( def->maxVelocityForce )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidVec3(def.angularVelocity), "b3IsValidVec3( def->angularVelocity )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxVelocityTorque), "b3IsValidFloat( def->maxVelocityTorque )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.linearHertz), "b3IsValidFloat( def->linearHertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.linearDampingRatio), "b3IsValidFloat( def->linearDampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxSpringForce), "b3IsValidFloat( def->maxSpringForce )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.angularHertz), "b3IsValidFloat( def->angularHertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.angularDampingRatio), "b3IsValidFloat( def->angularDampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxSpringTorque), "b3IsValidFloat( def->maxSpringTorque )", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_motorJoint);

    const joint = &pair.jointSim.unnamed_0.motorJoint;
    joint.* = std.mem.zeroes(c.b3MotorJoint);
    joint.linearVelocity = def.linearVelocity;
    joint.maxVelocityForce = def.maxVelocityForce;
    joint.angularVelocity = def.angularVelocity;
    joint.maxVelocityTorque = def.maxVelocityTorque;
    joint.linearHertz = def.linearHertz;
    joint.linearDampingRatio = def.linearDampingRatio;
    joint.maxSpringForce = def.maxSpringForce;
    joint.angularHertz = def.angularHertz;
    joint.angularDampingRatio = def.angularDampingRatio;
    joint.maxSpringTorque = def.maxSpringTorque;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateMotorJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateMoverJoint(worldId: c.b3WorldId, def: *const c.b3MoverJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidVec3(def.linearVelocity), "b3IsValidVec3( def->linearVelocity )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxForce) and def.maxForce >= 0.0, "b3IsValidFloat( def->maxForce ) && def->maxForce >= 0.0f", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_moverJoint);

    const joint = &pair.jointSim.unnamed_0.moverJoint;
    joint.* = std.mem.zeroes(c.b3MoverJoint);
    joint.linearVelocity = def.linearVelocity;
    joint.maxForce = def.maxForce;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateMoverJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreatePogoJoint(worldId: c.b3WorldId, def: *const c.b3PogoJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidVec3(def.normal) and c.b3IsNormalized(def.normal), "b3IsValidVec3( def->normal ) && b3IsNormalized( def->normal )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.restLength) and def.restLength >= 0.0, "b3IsValidFloat( def->restLength ) && def->restLength >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.hertz) and def.hertz >= 0.0, "b3IsValidFloat( def->hertz ) && def->hertz >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.dampingRatio) and def.dampingRatio >= 0.0, "b3IsValidFloat( def->dampingRatio ) && def->dampingRatio >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxTensionForce) and def.maxTensionForce >= 0.0, "b3IsValidFloat( def->maxTensionForce ) && def->maxTensionForce >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxCompressionForce) and def.maxCompressionForce >= 0.0, "b3IsValidFloat( def->maxCompressionForce ) && def->maxCompressionForce >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.impulse), "b3IsValidFloat( def->impulse )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.velocity), "b3IsValidFloat( def->velocity )", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_pogoJoint);

    const joint = &pair.jointSim.unnamed_0.pogoJoint;
    joint.* = std.mem.zeroes(c.b3PogoJoint);
    joint.normal = def.normal;
    joint.restLength = def.restLength;
    joint.hertz = def.hertz;
    joint.dampingRatio = def.dampingRatio;
    joint.maxTensionForce = def.maxTensionForce;
    joint.maxCompressionForce = def.maxCompressionForce;
    joint.impulse = def.impulse;
    joint.velocity = def.velocity;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreatePogoJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateTireJoint(worldId: c.b3WorldId, def: *const c.b3TireJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidVec3(def.normal) and c.b3IsNormalized(def.normal), "b3IsValidVec3( def->normal ) && b3IsNormalized( def->normal )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.radius) and def.radius >= 0.0, "b3IsValidFloat( def->radius ) && def->radius >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.halfWidth) and 0.0 <= def.halfWidth and def.halfWidth <= def.radius, "b3IsValidFloat( def->halfWidth ) && 0.0f <= def->halfWidth && def->halfWidth <= def->radius", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxSuspensionLength) and def.maxSuspensionLength >= 0.0, "b3IsValidFloat( def->maxSuspensionLength ) && def->maxSuspensionLength >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.restLength) and def.restLength >= 0.0, "b3IsValidFloat( def->restLength ) && def->restLength >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.suspensionHertz) and def.suspensionHertz >= 0.0, "b3IsValidFloat( def->suspensionHertz ) && def->suspensionHertz >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.suspensionDampingRatio) and def.suspensionDampingRatio >= 0.0, "b3IsValidFloat( def->suspensionDampingRatio ) && def->suspensionDampingRatio >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.bumpDampingRatio) and def.bumpDampingRatio >= 0.0, "b3IsValidFloat( def->bumpDampingRatio ) && def->bumpDampingRatio >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxSuspensionForce) and def.maxSuspensionForce >= 0.0, "b3IsValidFloat( def->maxSuspensionForce ) && def->maxSuspensionForce >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.bumpStopHertz) and def.bumpStopHertz >= 0.0, "b3IsValidFloat( def->bumpStopHertz ) && def->bumpStopHertz >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.bumpStopDampingRatio) and def.bumpStopDampingRatio >= 0.0, "b3IsValidFloat( def->bumpStopDampingRatio ) && def->bumpStopDampingRatio >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lateralFriction) and def.lateralFriction >= 0.0, "b3IsValidFloat( def->lateralFriction ) && def->lateralFriction >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.rollingFriction) and def.rollingFriction >= 0.0, "b3IsValidFloat( def->rollingFriction ) && def->rollingFriction >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.rollingResistance) and def.rollingResistance >= 0.0, "b3IsValidFloat( def->rollingResistance ) && def->rollingResistance >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.brakeForce) and def.brakeForce >= 0.0, "b3IsValidFloat( def->brakeForce ) && def->brakeForce >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.tireForceHeight), "b3IsValidFloat( def->tireForceHeight )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.suspensionImpulse), "b3IsValidFloat( def->suspensionImpulse )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.stopImpulse), "b3IsValidFloat( def->stopImpulse )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lateralImpulse), "b3IsValidFloat( def->lateralImpulse )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.rollingImpulse), "b3IsValidFloat( def->rollingImpulse )", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_tireJoint);

    const rotationA = c.b3GetBodyTransform(world, pair.jointSim.bodyIdA).q;

    const joint = &pair.jointSim.unnamed_0.tireJoint;
    joint.* = std.mem.zeroes(c.b3TireJoint);
    joint.localNormal = c.b3InvRotateVector(rotationA, def.normal);
    joint.radius = def.radius;
    joint.halfWidth = def.halfWidth;
    joint.maxLength = def.maxSuspensionLength;
    joint.restLength = def.restLength;
    joint.hertz = def.suspensionHertz;
    joint.dampingRatio = def.suspensionDampingRatio;
    joint.bumpDampingRatio = def.bumpDampingRatio;
    joint.maxSuspensionForce = def.maxSuspensionForce;
    joint.stopHertz = def.bumpStopHertz;
    joint.stopDampingRatio = def.bumpStopDampingRatio;
    joint.lateralFriction = def.lateralFriction;
    joint.rollingFriction = def.rollingFriction;
    joint.rollingResistance = def.rollingResistance;
    joint.brakeForce = def.brakeForce;
    joint.forceHeight = def.tireForceHeight;
    joint.suspensionImpulse = c.b3MaxFloat(def.suspensionImpulse, 0.0);
    joint.stopImpulse = c.b3MaxFloat(def.stopImpulse, 0.0);
    joint.lateralImpulse = def.lateralImpulse;
    joint.rollingImpulse = def.rollingImpulse;
    joint.indexA = c.B3_NULL_INDEX;
    joint.indexB = c.B3_NULL_INDEX;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateTireJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateFilterJoint(worldId: c.b3WorldId, def: *const c.b3FilterJointDef) c.b3JointId {
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", @src().fn_name)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_filterJoint);

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateFilterJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateMotionLockJoint(worldId: c.b3WorldId, def: *const c.b3MotionLockJointDef) c.b3JointId {
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", @src().fn_name)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_motionLockJoint);

    const joint = &pair.jointSim.unnamed_0.motionLockJoint;
    joint.* = std.mem.zeroes(c.b3MotionLockJoint);
    joint.lockLinear[0] = def.lockLinearX;
    joint.lockLinear[1] = def.lockLinearY;
    joint.lockLinear[2] = def.lockLinearZ;
    joint.lockRotationXY = def.lockAngularXY;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateMotionLockJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateParallelJoint(worldId: c.b3WorldId, def: *const c.b3ParallelJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.hertz) and def.hertz >= 0.0, "b3IsValidFloat( def->hertz ) && def->hertz >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.dampingRatio) and def.dampingRatio >= 0.0, "b3IsValidFloat( def->dampingRatio ) && def->dampingRatio >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxTorque) and def.maxTorque >= 0.0, "b3IsValidFloat( def->maxTorque ) && def->maxTorque >= 0.0f", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_parallelJoint);

    const joint = &pair.jointSim.unnamed_0.parallelJoint;
    joint.* = std.mem.zeroes(c.b3ParallelJoint);
    joint.hertz = def.hertz;
    joint.dampingRatio = def.dampingRatio;
    joint.maxTorque = def.maxTorque;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateParallelJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreatePrismaticJoint(worldId: c.b3WorldId, def: *const c.b3PrismaticJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.hertz), "b3IsValidFloat( def->hertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.dampingRatio), "b3IsValidFloat( def->dampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.targetTranslation), "b3IsValidFloat( def->targetTranslation )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lowerTranslation), "b3IsValidFloat( def->lowerTranslation )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.upperTranslation), "b3IsValidFloat( def->upperTranslation )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxMotorForce), "b3IsValidFloat( def->maxMotorForce )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.motorSpeed), "b3IsValidFloat( def->motorSpeed )", f)) return null_joint;
    if (!util.checkInput(def.lowerTranslation <= def.upperTranslation, "def->lowerTranslation <= def->upperTranslation", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_prismaticJoint);

    const joint = &pair.jointSim.unnamed_0.prismaticJoint;
    joint.* = std.mem.zeroes(c.b3PrismaticJoint);
    joint.hertz = def.hertz;
    joint.dampingRatio = def.dampingRatio;
    joint.targetTranslation = def.targetTranslation;
    joint.lowerTranslation = def.lowerTranslation;
    joint.upperTranslation = def.upperTranslation;
    joint.maxMotorForce = def.maxMotorForce;
    joint.motorSpeed = def.motorSpeed;
    joint.enableSpring = def.enableSpring;
    joint.enableLimit = def.enableLimit;
    joint.enableMotor = def.enableMotor;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreatePrismaticJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateRevoluteJoint(worldId: c.b3WorldId, def: *const c.b3RevoluteJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.targetAngle), "b3IsValidFloat( def->targetAngle )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.hertz), "b3IsValidFloat( def->hertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.dampingRatio), "b3IsValidFloat( def->dampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxSpringTorque), "b3IsValidFloat( def->maxSpringTorque )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lowerAngle), "b3IsValidFloat( def->lowerAngle )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.upperAngle), "b3IsValidFloat( def->upperAngle )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxMotorTorque), "b3IsValidFloat( def->maxMotorTorque )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.motorSpeed), "b3IsValidFloat( def->motorSpeed )", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_revoluteJoint);

    const joint = &pair.jointSim.unnamed_0.revoluteJoint;
    joint.* = std.mem.zeroes(c.b3RevoluteJoint);
    joint.hertz = def.hertz;
    joint.dampingRatio = def.dampingRatio;
    joint.maxSpringTorque = c.b3MaxFloat(0.0, def.maxSpringTorque);
    joint.targetAngle = c.b3ClampFloat(def.targetAngle, -c.B3_PI, c.B3_PI);

    const lowerAngle = c.b3MinFloat(def.lowerAngle, def.upperAngle);
    const upperAngle = c.b3MaxFloat(def.lowerAngle, def.upperAngle);
    joint.lowerAngle = c.b3ClampFloat(lowerAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);
    joint.upperAngle = c.b3ClampFloat(upperAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);

    joint.maxMotorTorque = def.maxMotorTorque;
    joint.motorSpeed = def.motorSpeed;
    joint.enableSpring = def.enableSpring;
    joint.enableLimit = def.enableLimit;
    joint.enableMotor = def.enableMotor;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateRevoluteJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateSphericalJoint(worldId: c.b3WorldId, def: *const c.b3SphericalJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.hertz), "b3IsValidFloat( def->hertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.dampingRatio), "b3IsValidFloat( def->dampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidQuat(def.targetRotation), "b3IsValidQuat( def->targetRotation )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.coneAngle) and 0.0 <= def.coneAngle and def.coneAngle <= 0.99 * c.B3_PI, "b3IsValidFloat( def->coneAngle ) && 0.0f <= def->coneAngle && def->coneAngle <= 0.99f * B3_PI", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lowerTwistAngle), "b3IsValidFloat( def->lowerTwistAngle )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.upperTwistAngle), "b3IsValidFloat( def->upperTwistAngle )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxMotorTorque), "b3IsValidFloat( def->maxMotorTorque )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidVec3(def.motorVelocity), "b3IsValidVec3( def->motorVelocity )", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_sphericalJoint);

    const joint = &pair.jointSim.unnamed_0.sphericalJoint;
    joint.* = std.mem.zeroes(c.b3SphericalJoint);
    joint.hertz = def.hertz;
    joint.dampingRatio = def.dampingRatio;
    joint.targetRotation = def.targetRotation;
    joint.coneAngle = c.b3ClampFloat(def.coneAngle, 0.0, 0.5 * c.B3_PI);

    const lowerAngle = c.b3MinFloat(def.lowerTwistAngle, def.upperTwistAngle);
    const upperAngle = c.b3MaxFloat(def.lowerTwistAngle, def.upperTwistAngle);
    joint.lowerTwistAngle = c.b3ClampFloat(lowerAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);
    joint.upperTwistAngle = c.b3ClampFloat(upperAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);

    joint.maxMotorTorque = def.maxMotorTorque;
    joint.motorVelocity = def.motorVelocity;
    joint.enableSpring = def.enableSpring;
    joint.enableConeLimit = def.enableConeLimit;
    joint.enableTwistLimit = def.enableTwistLimit;
    joint.enableMotor = def.enableMotor;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateSphericalJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateWeldJoint(worldId: c.b3WorldId, def: *const c.b3WeldJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.angularHertz) and def.angularHertz >= 0.0, "b3IsValidFloat( def->angularHertz ) && def->angularHertz >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.angularDampingRatio) and def.angularDampingRatio >= 0.0, "b3IsValidFloat( def->angularDampingRatio ) && def->angularDampingRatio >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.linearHertz) and def.linearHertz >= 0.0, "b3IsValidFloat( def->linearHertz ) && def->linearHertz >= 0.0f", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.linearDampingRatio) and def.linearDampingRatio >= 0.0, "b3IsValidFloat( def->linearDampingRatio ) && def->linearDampingRatio >= 0.0f", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_weldJoint);

    const joint = &pair.jointSim.unnamed_0.weldJoint;
    joint.* = std.mem.zeroes(c.b3WeldJoint);
    joint.linearHertz = def.linearHertz;
    joint.linearDampingRatio = def.linearDampingRatio;
    joint.angularHertz = def.angularHertz;
    joint.angularDampingRatio = def.angularDampingRatio;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateWeldJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3CreateWheelJoint(worldId: c.b3WorldId, def: *const c.b3WheelJointDef) c.b3JointId {
    const f = @src().fn_name;
    base.assert(def.base.internalValue == c.B3_SECRET_COOKIE);
    if (!util.checkInput(isValidJointDef(&def.base), "b3IsValidJointDef( &def->base )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.suspensionHertz), "b3IsValidFloat( def->suspensionHertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.suspensionDampingRatio), "b3IsValidFloat( def->suspensionDampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lowerSuspensionLimit), "b3IsValidFloat( def->lowerSuspensionLimit )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.upperSuspensionLimit), "b3IsValidFloat( def->upperSuspensionLimit )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxSpinTorque), "b3IsValidFloat( def->maxSpinTorque )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.spinSpeed), "b3IsValidFloat( def->spinSpeed )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.steeringHertz), "b3IsValidFloat( def->steeringHertz )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.steeringDampingRatio), "b3IsValidFloat( def->steeringDampingRatio )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.targetSteeringAngle), "b3IsValidFloat( def->targetSteeringAngle )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.maxSteeringTorque), "b3IsValidFloat( def->maxSteeringTorque )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.lowerSteeringLimit), "b3IsValidFloat( def->lowerSteeringLimit )", f)) return null_joint;
    if (!util.checkInput(c.b3IsValidFloat(def.upperSteeringLimit), "b3IsValidFloat( def->upperSteeringLimit )", f)) return null_joint;
    if (!util.checkInput(def.lowerSuspensionLimit <= def.upperSuspensionLimit, "def->lowerSuspensionLimit <= def->upperSuspensionLimit", f)) return null_joint;

    const world = unlockedWorld(worldId) orelse return null_joint;

    const pair = createJoint(world, &def.base, c.b3_wheelJoint);

    const joint = &pair.jointSim.unnamed_0.wheelJoint;
    joint.* = std.mem.zeroes(c.b3WheelJoint);
    joint.enableSuspensionSpring = def.enableSuspensionSpring;
    joint.suspensionHertz = def.suspensionHertz;
    joint.suspensionDampingRatio = def.suspensionDampingRatio;
    joint.enableSuspensionLimit = def.enableSuspensionLimit;
    joint.lowerSuspensionLimit = def.lowerSuspensionLimit;
    joint.upperSuspensionLimit = def.upperSuspensionLimit;
    joint.enableSpinMotor = def.enableSpinMotor;
    joint.maxSpinTorque = def.maxSpinTorque;
    joint.spinSpeed = def.spinSpeed;

    joint.enableSteering = def.enableSteering;
    joint.steeringHertz = def.steeringHertz;
    joint.steeringDampingRatio = def.steeringDampingRatio;
    joint.targetSteeringAngle = def.targetSteeringAngle;
    joint.maxSteeringTorque = def.maxSteeringTorque;
    joint.enableSteeringLimit = def.enableSteeringLimit;
    joint.lowerSteeringLimit = def.lowerSteeringLimit;
    joint.upperSteeringLimit = def.upperSteeringLimit;

    const jointId = makeJointId(world, pair);
    util.recCreate(world, "CreateWheelJoint", jointId, .{ worldId, def.* });
    return jointId;
}

pub export fn b3DestroyJointInternal(world: *c.b3World, joint: *c.b3Joint, wakeBodies: bool) void {
    const jointId = joint.jointId;

    const edgeA = &joint.edges[0];
    const edgeB = &joint.edges[1];

    const idA = edgeA.bodyId;
    const idB = edgeB.bodyId;
    const bodyA = array.get(&world.bodies, idA);
    const bodyB = array.get(&world.bodies, idB);

    // Remove from body A
    if (edgeA.prevKey != c.B3_NULL_INDEX) {
        const prevJoint = array.get(&world.joints, edgeA.prevKey >> 1);
        const prevEdge = &prevJoint.edges[@intCast(edgeA.prevKey & 1)];
        prevEdge.nextKey = edgeA.nextKey;
    }

    if (edgeA.nextKey != c.B3_NULL_INDEX) {
        const nextJoint = array.get(&world.joints, edgeA.nextKey >> 1);
        const nextEdge = &nextJoint.edges[@intCast(edgeA.nextKey & 1)];
        nextEdge.prevKey = edgeA.prevKey;
    }

    const edgeKeyA = (jointId << 1) | 0;
    if (bodyA.headJointKey == edgeKeyA) {
        bodyA.headJointKey = edgeA.nextKey;
    }

    bodyA.jointCount -= 1;

    // Remove from body B
    if (edgeB.prevKey != c.B3_NULL_INDEX) {
        const prevJoint = array.get(&world.joints, edgeB.prevKey >> 1);
        const prevEdge = &prevJoint.edges[@intCast(edgeB.prevKey & 1)];
        prevEdge.nextKey = edgeB.nextKey;
    }

    if (edgeB.nextKey != c.B3_NULL_INDEX) {
        const nextJoint = array.get(&world.joints, edgeB.nextKey >> 1);
        const nextEdge = &nextJoint.edges[@intCast(edgeB.nextKey & 1)];
        nextEdge.prevKey = edgeB.prevKey;
    }

    const edgeKeyB = (jointId << 1) | 1;
    if (bodyB.headJointKey == edgeKeyB) {
        bodyB.headJointKey = edgeB.nextKey;
    }

    bodyB.jointCount -= 1;

    if (joint.islandId != c.B3_NULL_INDEX) {
        base.assert(joint.setIndex > c.b3_disabledSet);
        c.b3UnlinkJoint(world, joint);
    } else {
        base.assert(joint.setIndex <= c.b3_disabledSet);
    }

    // Remove joint from solver set that owns it
    const setIndex = joint.setIndex;
    const localIndex = joint.localIndex;

    if (setIndex == c.b3_awakeSet) {
        c.b3RemoveJointFromGraph(world, joint.edges[0].bodyId, joint.edges[1].bodyId, joint.colorIndex, localIndex);
    } else {
        const set: *c.b3SolverSet = c.b3GetSolverSet(world, setIndex);
        const movedIndex = array.removeSwap(&set.jointSims, localIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            // Fix moved joint
            const movedJointSim = &set.jointSims.data[@intCast(localIndex)];
            const movedId = movedJointSim.jointId;
            const movedJoint = array.get(&world.joints, movedId);
            base.assert(movedJoint.localIndex == movedIndex);
            movedJoint.localIndex = localIndex;
        }
    }

    // Free joint and id (preserve joint revision)
    joint.setIndex = c.B3_NULL_INDEX;
    joint.localIndex = c.B3_NULL_INDEX;
    joint.colorIndex = c.B3_NULL_INDEX;
    joint.jointId = c.B3_NULL_INDEX;
    c.b3FreeId(&world.jointIdPool, jointId);

    if (wakeBodies) {
        _ = c.b3WakeBody(world, bodyA);
        _ = c.b3WakeBody(world, bodyB);
    }

    c.b3ValidateSolverSets(world);
}

pub export fn b3DestroyJoint(jointId: c.b3JointId, wakeAttached: bool) void {
    const world: *c.b3World = @as(?*c.b3World, c.b3GetWorld(jointId.world0)) orelse return;

    util.rec(world, "DestroyJoint", .{ jointId, wakeAttached });

    const joint = b3GetJointFullId(world, jointId);

    b3DestroyJointInternal(world, joint, wakeAttached);
}

pub export fn b3Joint_GetType(jointId: c.b3JointId) c.b3JointType {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return b3GetJointFullId(world, jointId).type;
}

pub export fn b3Joint_GetBodyA(jointId: c.b3JointId) c.b3BodyId {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return c.b3MakeBodyId(world, joint.edges[0].bodyId);
}

pub export fn b3Joint_GetBodyB(jointId: c.b3JointId) c.b3BodyId {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return c.b3MakeBodyId(world, joint.edges[1].bodyId);
}

pub export fn b3Joint_GetWorld(jointId: c.b3JointId) c.b3WorldId {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return .{ .index1 = jointId.world0 +% 1, .generation = world.generation };
}

pub export fn b3Joint_SetLocalFrameA(jointId: c.b3JointId, localFrame: c.b3Transform) void {
    if (!util.checkInput(c.b3IsValidTransform(localFrame), "b3IsValidTransform( localFrame )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "JointSetLocalFrameA", .{ jointId, localFrame });
    const joint = b3GetJointFullId(world, jointId);
    b3GetJointSim(world, joint).localFrameA = localFrame;
}

pub export fn b3Joint_GetLocalFrameA(jointId: c.b3JointId) c.b3Transform {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return b3GetJointSim(world, joint).localFrameA;
}

pub export fn b3Joint_SetLocalFrameB(jointId: c.b3JointId, localFrame: c.b3Transform) void {
    if (!util.checkInput(c.b3IsValidTransform(localFrame), "b3IsValidTransform( localFrame )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "JointSetLocalFrameB", .{ jointId, localFrame });
    const joint = b3GetJointFullId(world, jointId);
    b3GetJointSim(world, joint).localFrameB = localFrame;
}

pub export fn b3Joint_GetLocalFrameB(jointId: c.b3JointId) c.b3Transform {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return b3GetJointSim(world, joint).localFrameB;
}

pub export fn b3Joint_SetCollideConnected(jointId: c.b3JointId, shouldCollide: bool) void {
    const world: *c.b3World = @as(?*c.b3World, c.b3GetUnlockedWorld(jointId.world0)) orelse return;

    util.rec(world, "JointSetCollideConnected", .{ jointId, shouldCollide });

    const joint = b3GetJointFullId(world, jointId);
    if (joint.collideConnected == shouldCollide) {
        return;
    }

    joint.collideConnected = shouldCollide;

    const bodyA = array.get(&world.bodies, joint.edges[0].bodyId);
    const bodyB = array.get(&world.bodies, joint.edges[1].bodyId);

    if (shouldCollide) {
        // need to tell the broad-phase to look for new pairs for one of the
        // two bodies. Pick the one with the fewest shapes.
        const shapeCountA = bodyA.shapeCount;
        const shapeCountB = bodyB.shapeCount;

        var shapeId = if (shapeCountA < shapeCountB) bodyA.headShapeId else bodyB.headShapeId;
        while (shapeId != c.B3_NULL_INDEX) {
            const shape = array.get(&world.shapes, shapeId);

            if (shape.proxyKey != c.B3_NULL_INDEX) {
                c.b3BroadPhase_MarkProxyMovedSerial(&world.broadPhase, shape.proxyKey);
            }

            shapeId = shape.nextShapeId;
        }
    } else {
        destroyContactsBetweenBodies(world, bodyA, bodyB);
    }
}

pub export fn b3Joint_GetCollideConnected(jointId: c.b3JointId) bool {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return b3GetJointFullId(world, jointId).collideConnected;
}

pub export fn b3Joint_SetUserData(jointId: c.b3JointId, userData: ?*anyopaque) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    b3GetJointFullId(world, jointId).userData = userData;
}

pub export fn b3Joint_GetUserData(jointId: c.b3JointId) ?*anyopaque {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return b3GetJointFullId(world, jointId).userData;
}

pub export fn b3Joint_WakeBodies(jointId: c.b3JointId) void {
    const world: *c.b3World = @as(?*c.b3World, c.b3GetUnlockedWorld(jointId.world0)) orelse return;

    util.rec(world, "JointWakeBodies", .{jointId});

    world.locked = true;

    const joint = b3GetJointFullId(world, jointId);
    const bodyA = array.get(&world.bodies, joint.edges[0].bodyId);
    const bodyB = array.get(&world.bodies, joint.edges[1].bodyId);

    _ = c.b3WakeBody(world, bodyA);
    _ = c.b3WakeBody(world, bodyB);

    world.locked = false;
}

pub export fn b3Joint_IsAwake(jointId: c.b3JointId) bool {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);

    // Cheaper than checking if the bodies are awake.
    return joint.setIndex == c.b3_awakeSet;
}

fn getJointSimTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    switch (sim.type) {
        c.b3_parallelJoint => return c.b3GetParallelJointTorque(world, sim),
        c.b3_distanceJoint => return c.b3Vec3_zero,
        c.b3_filterJoint => return c.b3Vec3_zero,
        c.b3_motorJoint => return c.b3GetMotorJointTorque(world, sim),
        c.b3_prismaticJoint => return c.b3GetPrismaticJointTorque(world, sim),
        c.b3_revoluteJoint => return c.b3GetRevoluteJointTorque(world, sim),
        c.b3_sphericalJoint => return c.b3GetSphericalJointTorque(world, sim),
        c.b3_weldJoint => return c.b3GetWeldJointTorque(world, sim),
        c.b3_wheelJoint => return c.b3GetWheelJointTorque(world, sim),
        c.b3_moverJoint, c.b3_pogoJoint, c.b3_tireJoint => return c.b3Vec3_zero,
        c.b3_motionLockJoint => return c.b3GetMotionLockJointTorque(world, sim),
        else => {
            base.assert(false);
            return c.b3Vec3_zero;
        },
    }
}

pub export fn b3GetJointReaction(world: *c.b3World, sim: *c.b3JointSim, invTimeStep: f32, force: *f32, torque: *f32) void {
    var linearImpulse: f32 = 0.0;

    switch (sim.type) {
        c.b3_distanceJoint => {
            const joint = &sim.unnamed_0.distanceJoint;
            linearImpulse = c.b3AbsFloat(joint.impulse + joint.lowerImpulse - joint.upperImpulse + joint.motorImpulse);
        },

        c.b3_motorJoint => {
            const joint = &sim.unnamed_0.motorJoint;
            linearImpulse = c.b3Length(c.b3Add(joint.linearVelocityImpulse, joint.linearSpringImpulse));
        },

        c.b3_prismaticJoint => {
            const joint = &sim.unnamed_0.prismaticJoint;
            const impulse = c.b3Vec3{
                .x = joint.motorImpulse + joint.lowerImpulse - joint.upperImpulse,
                .y = joint.perpImpulse.x,
                .z = joint.perpImpulse.y,
            };
            linearImpulse = c.b3Length(impulse);
        },

        c.b3_revoluteJoint => linearImpulse = c.b3Length(sim.unnamed_0.revoluteJoint.linearImpulse),

        c.b3_sphericalJoint => linearImpulse = c.b3Length(sim.unnamed_0.sphericalJoint.linearImpulse),

        c.b3_weldJoint => linearImpulse = c.b3Length(sim.unnamed_0.weldJoint.linearImpulse),

        c.b3_wheelJoint => {
            const joint = &sim.unnamed_0.wheelJoint;
            const perpImpulse = joint.linearImpulse;
            const axialImpulse = joint.suspensionSpringImpulse + joint.lowerSuspensionImpulse - joint.upperSuspensionImpulse;
            linearImpulse = @sqrt(perpImpulse.x * perpImpulse.x + perpImpulse.y * perpImpulse.y + axialImpulse * axialImpulse);
        },

        c.b3_moverJoint => linearImpulse = c.b3Length2(sim.unnamed_0.moverJoint.impulse),

        c.b3_pogoJoint => linearImpulse = c.b3AbsFloat(sim.unnamed_0.pogoJoint.impulse),

        c.b3_tireJoint => {
            const joint = &sim.unnamed_0.tireJoint;
            const impulse = c.b3Vec3{
                .x = joint.suspensionImpulse + joint.stopImpulse,
                .y = joint.lateralImpulse,
                .z = joint.rollingImpulse,
            };
            linearImpulse = c.b3Length(impulse);
        },

        c.b3_motionLockJoint => linearImpulse = c.b3Length(sim.unnamed_0.motionLockJoint.linearImpulse),

        else => {},
    }

    force.* = linearImpulse * invTimeStep;

    const torqueVector = getJointSimTorque(world, sim);
    torque.* = c.b3Length(torqueVector);
}

fn getJointConstraintForce(world: *c.b3World, joint: *c.b3Joint) c.b3Vec3 {
    const sim = b3GetJointSim(world, joint);

    switch (joint.type) {
        c.b3_parallelJoint => return c.b3Vec3_zero,
        c.b3_distanceJoint => return c.b3GetDistanceJointForce(world, sim),
        c.b3_filterJoint => return c.b3Vec3_zero,
        c.b3_motorJoint => return c.b3GetMotorJointForce(world, sim),
        c.b3_prismaticJoint => return c.b3GetPrismaticJointForce(world, sim),
        c.b3_revoluteJoint => return c.b3GetRevoluteJointForce(world, sim),
        c.b3_sphericalJoint => return c.b3GetSphericalJointForce(world, sim),
        c.b3_weldJoint => return c.b3GetWeldJointForce(world, sim),
        c.b3_wheelJoint => return c.b3GetWheelJointForce(world, sim),
        c.b3_moverJoint => return c.b3GetMoverJointForce(world, sim),
        c.b3_pogoJoint => return c.b3GetPogoJointForce(world, sim),
        c.b3_tireJoint => return c.b3GetTireJointForce(world, sim),
        c.b3_motionLockJoint => return c.b3GetMotionLockJointForce(world, sim),
        else => {
            base.assert(false);
            return c.b3Vec3_zero;
        },
    }
}

fn getJointConstraintTorque(world: *c.b3World, joint: *c.b3Joint) c.b3Vec3 {
    return getJointSimTorque(world, b3GetJointSim(world, joint));
}

pub export fn b3Joint_GetConstraintForce(jointId: c.b3JointId) c.b3Vec3 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return getJointConstraintForce(world, joint);
}

pub export fn b3Joint_GetConstraintTorque(jointId: c.b3JointId) c.b3Vec3 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    return getJointConstraintTorque(world, joint);
}

pub export fn b3Joint_GetLinearSeparation(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    const sim = b3GetJointSim(world, joint);

    const xfA = c.b3GetBodyTransform(world, joint.edges[0].bodyId);
    const xfB = c.b3GetBodyTransform(world, joint.edges[1].bodyId);

    const pA = c.b3TransformWorldPoint(xfA, sim.localFrameA.p);
    const pB = c.b3TransformWorldPoint(xfB, sim.localFrameB.p);
    const dp = c.b3SubPos(pB, pA);

    switch (joint.type) {
        c.b3_parallelJoint => return 0.0,

        c.b3_distanceJoint => {
            const distanceJoint = &sim.unnamed_0.distanceJoint;
            const length = c.b3Length(dp);
            if (distanceJoint.enableSpring) {
                if (distanceJoint.enableLimit) {
                    if (length < distanceJoint.minLength) {
                        return distanceJoint.minLength - length;
                    }

                    if (length > distanceJoint.maxLength) {
                        return length - distanceJoint.maxLength;
                    }

                    return 0.0;
                }

                return 0.0;
            }

            return c.b3AbsFloat(length - distanceJoint.length);
        },

        c.b3_motorJoint => return 0.0,
        c.b3_moverJoint => return 0.0,
        c.b3_pogoJoint => return 0.0,
        c.b3_tireJoint => return 0.0,
        c.b3_filterJoint => return 0.0,

        c.b3_motionLockJoint => {
            const motionLockJoint = &sim.unnamed_0.motionLockJoint;
            var localDelta = c.b3InvRotateVector(c.b3MulQuat(xfA.q, sim.localFrameA.q), dp);
            localDelta.x = if (motionLockJoint.lockLinear[0]) localDelta.x else 0.0;
            localDelta.y = if (motionLockJoint.lockLinear[1]) localDelta.y else 0.0;
            localDelta.z = if (motionLockJoint.lockLinear[2]) localDelta.z else 0.0;
            return c.b3Length(localDelta);
        },

        c.b3_prismaticJoint => {
            const prismaticJoint = &sim.unnamed_0.prismaticJoint;
            const axisA = c.b3RotateVector(xfA.q, c.b3Vec3_axisX);
            const perpA = c.b3Perp(axisA);
            const perpendicularSeparation = c.b3AbsFloat(c.b3Dot(perpA, dp));
            var limitSeparation: f32 = 0.0;

            if (prismaticJoint.enableLimit) {
                const translation = c.b3Dot(axisA, dp);
                if (translation < prismaticJoint.lowerTranslation) {
                    limitSeparation = prismaticJoint.lowerTranslation - translation;
                }

                if (prismaticJoint.upperTranslation < translation) {
                    limitSeparation = translation - prismaticJoint.upperTranslation;
                }
            }

            return @sqrt(perpendicularSeparation * perpendicularSeparation + limitSeparation * limitSeparation);
        },

        c.b3_revoluteJoint => return c.b3Length(dp),

        c.b3_sphericalJoint => return c.b3Length(dp),

        c.b3_weldJoint => {
            const weldJoint = &sim.unnamed_0.weldJoint;
            if (weldJoint.linearHertz == 0.0) {
                return c.b3Length(dp);
            }

            return 0.0;
        },

        c.b3_wheelJoint => {
            const wheelJoint = &sim.unnamed_0.wheelJoint;
            const axisA = c.b3RotateVector(xfA.q, c.b3Vec3_axisX);
            const perpA = c.b3Perp(axisA);
            const perpendicularSeparation = c.b3AbsFloat(c.b3Dot(perpA, dp));
            var limitSeparation: f32 = 0.0;

            if (wheelJoint.enableSuspensionLimit) {
                const translation = c.b3Dot(axisA, dp);
                if (translation < wheelJoint.lowerSuspensionLimit) {
                    limitSeparation = wheelJoint.lowerSuspensionLimit - translation;
                }

                if (wheelJoint.upperSuspensionLimit < translation) {
                    limitSeparation = translation - wheelJoint.upperSuspensionLimit;
                }
            }

            return @sqrt(perpendicularSeparation * perpendicularSeparation + limitSeparation * limitSeparation);
        },

        else => {
            base.assert(false);
            return 0.0;
        },
    }
}

pub export fn b3Joint_GetAngularSeparation(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = b3GetJointFullId(world, jointId);
    const sim = b3GetJointSim(world, joint);

    const xfA = c.b3GetBodyTransform(world, joint.edges[0].bodyId);
    const xfB = c.b3GetBodyTransform(world, joint.edges[1].bodyId);

    var relQ = c.b3InvMulQuat(xfA.q, xfB.q);

    switch (joint.type) {
        c.b3_parallelJoint => {
            // Remove hinge angle
            relQ.v.z = 0.0;
            return util.quatAngle(relQ);
        },

        c.b3_distanceJoint => return 0.0,
        c.b3_motorJoint => return 0.0,
        c.b3_moverJoint => return 0.0,
        c.b3_pogoJoint => return 0.0,
        c.b3_tireJoint => return 0.0,
        c.b3_filterJoint => return 0.0,

        c.b3_motionLockJoint => {
            if (sim.unnamed_0.motionLockJoint.lockRotationXY == false) {
                return 0.0;
            }

            const axisA = c.b3RotateVector(c.b3MulQuat(xfA.q, sim.localFrameA.q), c.b3Vec3_axisZ);
            const axisB = c.b3RotateVector(c.b3MulQuat(xfB.q, sim.localFrameB.q), c.b3Vec3_axisZ);
            return util.atan2(c.b3Length(c.b3Cross(axisA, axisB)), c.b3Dot(axisA, axisB));
        },

        c.b3_prismaticJoint => return util.quatAngle(relQ),

        c.b3_revoluteJoint => {
            const revoluteJoint = &sim.unnamed_0.revoluteJoint;
            if (revoluteJoint.enableLimit) {
                const angle = util.twistAngle(relQ);
                if (angle < revoluteJoint.lowerAngle) {
                    return util.quatAngle(relQ);
                }

                if (revoluteJoint.upperAngle < angle) {
                    return util.quatAngle(relQ);
                }
            }

            // Remove hinge angle
            relQ.v.z = 0.0;
            return util.quatAngle(relQ);
        },

        c.b3_sphericalJoint => {
            const sphericalJoint = &sim.unnamed_0.sphericalJoint;
            var sum: f32 = 0.0;
            if (sphericalJoint.enableConeLimit) {
                const swingAngle = util.swingAngle(relQ);
                sum += c.b3MaxFloat(0.0, swingAngle - sphericalJoint.coneAngle);
            }

            if (sphericalJoint.enableTwistLimit) {
                const twistAngle = util.twistAngle(relQ);
                sum += c.b3MaxFloat(0.0, sphericalJoint.lowerTwistAngle - twistAngle);
                sum += c.b3MaxFloat(0.0, twistAngle - sphericalJoint.upperTwistAngle);
            }

            return sum;
        },

        c.b3_weldJoint => {
            const weldJoint = &sim.unnamed_0.weldJoint;
            if (weldJoint.angularHertz == 0.0) {
                return util.quatAngle(relQ);
            }

            return 0.0;
        },

        c.b3_wheelJoint => {
            // todo
            base.assert(false);
            return 0.0;
        },

        else => {
            base.assert(false);
            return 0.0;
        },
    }
}

pub export fn b3PrepareJoint(joint: *c.b3JointSim, context: *c.b3StepContext) void {
    // Clamp joint hertz based on the time step to reduce jitter.
    const hertz = c.b3MinFloat(joint.constraintHertz, 0.25 * context.inv_h);
    joint.constraintSoftness = c.b3MakeSoft(hertz, joint.constraintDampingRatio, context.h);

    switch (joint.type) {
        c.b3_parallelJoint => c.b3PrepareParallelJoint(joint, context),
        c.b3_distanceJoint => c.b3PrepareDistanceJoint(joint, context),
        c.b3_filterJoint => {},
        c.b3_motorJoint => c.b3PrepareMotorJoint(joint, context),
        c.b3_prismaticJoint => c.b3PreparePrismaticJoint(joint, context),
        c.b3_revoluteJoint => c.b3PrepareRevoluteJoint(joint, context),
        c.b3_sphericalJoint => c.b3PrepareSphericalJoint(joint, context),
        c.b3_weldJoint => c.b3PrepareWeldJoint(joint, context),
        c.b3_wheelJoint => c.b3PrepareWheelJoint(joint, context),
        c.b3_moverJoint => c.b3PrepareMoverJoint(joint, context),
        c.b3_pogoJoint => c.b3PreparePogoJoint(joint, context),
        c.b3_tireJoint => c.b3PrepareTireJoint(joint, context),
        c.b3_motionLockJoint => c.b3PrepareMotionLockJoint(joint, context),
        else => base.assert(false),
    }
}

pub export fn b3WarmStartJoint(joint: *c.b3JointSim, context: *c.b3StepContext) void {
    switch (joint.type) {
        c.b3_parallelJoint => c.b3WarmStartParallelJoint(joint, context),
        c.b3_distanceJoint => c.b3WarmStartDistanceJoint(joint, context),
        c.b3_filterJoint => {},
        c.b3_motorJoint => c.b3WarmStartMotorJoint(joint, context),
        c.b3_prismaticJoint => c.b3WarmStartPrismaticJoint(joint, context),
        c.b3_revoluteJoint => c.b3WarmStartRevoluteJoint(joint, context),
        c.b3_sphericalJoint => c.b3WarmStartSphericalJoint(joint, context),
        c.b3_weldJoint => c.b3WarmStartWeldJoint(joint, context),
        c.b3_wheelJoint => c.b3WarmStartWheelJoint(joint, context),
        c.b3_moverJoint => c.b3WarmStartMoverJoint(joint, context),
        c.b3_pogoJoint => c.b3WarmStartPogoJoint(joint, context),
        c.b3_tireJoint => c.b3WarmStartTireJoint(joint, context),
        c.b3_motionLockJoint => c.b3WarmStartMotionLockJoint(joint, context),
        else => base.assert(false),
    }
}

pub export fn b3SolveJoint(joint: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    switch (joint.type) {
        c.b3_parallelJoint => c.b3SolveParallelJoint(joint, context),
        c.b3_distanceJoint => c.b3SolveDistanceJoint(joint, context, useBias),
        c.b3_filterJoint => {},
        c.b3_motorJoint => c.b3SolveMotorJoint(joint, context),
        c.b3_prismaticJoint => c.b3SolvePrismaticJoint(joint, context, useBias),
        c.b3_revoluteJoint => c.b3SolveRevoluteJoint(joint, context, useBias),
        c.b3_sphericalJoint => c.b3SolveSphericalJoint(joint, context, useBias),
        c.b3_weldJoint => c.b3SolveWeldJoint(joint, context, useBias),
        c.b3_wheelJoint => c.b3SolveWheelJoint(joint, context, useBias),
        c.b3_moverJoint => c.b3SolveMoverJoint(joint, context),
        c.b3_pogoJoint => c.b3SolvePogoJoint(joint, context, useBias),
        c.b3_tireJoint => c.b3SolveTireJoint(joint, context, useBias),
        c.b3_motionLockJoint => c.b3SolveMotionLockJoint(joint, context, useBias),
        else => base.assert(false),
    }
}

/// The overflow color's joint sims. b3TracyCZoneNC/End compile to nothing
/// without BOX3D_PROFILE, so the _Overflow loops carry no zone calls.
fn overflowJoints(context: *c.b3StepContext) []c.b3JointSim {
    const graph: *c.b3ConstraintGraph = context.graph;
    const jointSims = &graph.colors[@intCast(c.B3_OVERFLOW_INDEX)].jointSims;
    if (jointSims.count == 0) return &.{};
    return jointSims.data[0..@intCast(jointSims.count)];
}

pub export fn b3PrepareJoints_Overflow(context: *c.b3StepContext) void {
    for (overflowJoints(context)) |*joint| {
        b3PrepareJoint(joint, context);
    }
}

pub export fn b3WarmStartJoints_Overflow(context: *c.b3StepContext) void {
    for (overflowJoints(context)) |*joint| {
        b3WarmStartJoint(joint, context);
    }
}

pub export fn b3SolveJoints_Overflow(context: *c.b3StepContext, useBias: bool) void {
    for (overflowJoints(context)) |*joint| {
        b3SolveJoint(joint, context, useBias);
    }
}

pub export fn b3DrawJoint(draw: *c.b3DebugDraw, world: *c.b3World, joint: *c.b3Joint) void {
    const bodyA = array.get(&world.bodies, joint.edges[0].bodyId);
    const bodyB = array.get(&world.bodies, joint.edges[1].bodyId);
    if (bodyA.setIndex == c.b3_disabledSet or bodyB.setIndex == c.b3_disabledSet) {
        return;
    }

    const jointSim = b3GetJointSim(world, joint);

    const transformA = c.b3GetBodyTransformQuick(world, bodyA);
    const transformB = c.b3GetBodyTransformQuick(world, bodyB);
    const pA = c.b3TransformWorldPoint(transformA, jointSim.localFrameA.p);
    const pB = c.b3TransformWorldPoint(transformB, jointSim.localFrameB.p);

    const color: c.b3HexColor = c.b3_colorDarkSeaGreen;

    const scale = c.b3MaxFloat(0.0001, draw.jointScale * joint.drawScale);

    switch (joint.type) {
        c.b3_parallelJoint => c.b3DrawParallelJoint(draw, jointSim, transformA, transformB, scale),
        c.b3_distanceJoint => c.b3DrawDistanceJoint(draw, jointSim, transformA, transformB),
        c.b3_filterJoint => draw.DrawSegmentFcn.?(pA, pB, c.b3_colorGold, draw.context),
        c.b3_motorJoint => {
            draw.DrawSegmentFcn.?(pA, pB, c.b3_colorPlum, draw.context);
            draw.DrawPointFcn.?(pA, 8.0, c.b3_colorYellowGreen, draw.context);
            draw.DrawPointFcn.?(pB, 8.0, c.b3_colorPlum, draw.context);
        },
        c.b3_prismaticJoint => c.b3DrawPrismaticJoint(draw, jointSim, transformA, transformB, scale),
        c.b3_revoluteJoint => c.b3DrawRevoluteJoint(draw, jointSim, transformA, transformB, scale),
        c.b3_sphericalJoint => c.b3DrawSphericalJoint(draw, jointSim, transformA, transformB, scale),
        c.b3_weldJoint => c.b3DrawWeldJoint(draw, jointSim, transformA, transformB, scale),
        c.b3_wheelJoint => c.b3DrawWheelJoint(draw, jointSim, transformA, transformB, scale),
        c.b3_moverJoint => c.b3DrawMoverJoint(draw, world, jointSim, transformA, transformB),
        c.b3_pogoJoint => c.b3DrawPogoJoint(draw, world, jointSim, transformA, transformB, scale),
        c.b3_tireJoint => c.b3DrawTireJoint(draw, world, jointSim, transformA, transformB, scale),
        c.b3_motionLockJoint => c.b3DrawMotionLockJoint(draw, jointSim, transformA, transformB, scale),
        else => {
            draw.DrawSegmentFcn.?(transformA.p, pA, color, draw.context);
            draw.DrawSegmentFcn.?(pA, pB, color, draw.context);
            draw.DrawSegmentFcn.?(transformB.p, pB, color, draw.context);
        },
    }

    if (draw.drawGraphColors) {
        const graphColors = [_]c.b3HexColor{
            c.b3_colorRed,    c.b3_colorOrange, c.b3_colorYellow,    c.b3_colorGreen,     c.b3_colorCyan,     c.b3_colorBlue,
            c.b3_colorViolet, c.b3_colorPink,   c.b3_colorChocolate, c.b3_colorGoldenRod, c.b3_colorCoral,    c.b3_colorRosyBrown,
            c.b3_colorAqua,   c.b3_colorPeru,   c.b3_colorLime,      c.b3_colorGold,      c.b3_colorPlum,     c.b3_colorSnow,
            c.b3_colorTeal,   c.b3_colorKhaki,  c.b3_colorSalmon,    c.b3_colorPeachPuff, c.b3_colorHoneyDew, c.b3_colorBlack,
        };
        comptime std.debug.assert(graphColors.len == c.B3_GRAPH_COLOR_COUNT);

        const colorIndex = joint.colorIndex;
        if (colorIndex != c.B3_NULL_INDEX) {
            const p = c.b3LerpPosition(pA, pB, 0.5);
            draw.DrawPointFcn.?(p, 5.0, graphColors[@intCast(colorIndex)], draw.context);
        }
    }

    if (draw.drawJointExtras and joint.type != c.b3_moverJoint and joint.type != c.b3_pogoJoint and
        joint.type != c.b3_tireJoint)
    {
        const force = getJointConstraintForce(world, joint);
        const torque = getJointConstraintTorque(world, joint);
        const p = c.b3LerpPosition(pA, pB, 0.5);

        draw.DrawSegmentFcn.?(p, c.b3OffsetPos(p, c.b3MulSV(draw.forceScale, force)), c.b3_colorAzure, draw.context);

        var buffer: [64]u8 = undefined;
        _ = c.snprintf(&buffer, 64, "f = %g, t = %g", @as(f64, c.b3Length(force)), @as(f64, c.b3Length(torque)));
        draw.DrawStringFcn.?(p, &buffer, c.b3_colorAzure, draw.context);
    }
}
