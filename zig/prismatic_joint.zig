//! Port of src/prismatic_joint.c.
const base = @import("base.zig");
const array = @import("array.zig");
const util = @import("joint_util.zig");
const c = base.c;

// Linear constraint (point-to-line)
// joint axis is along joint frame A local z-axis
// perpX and perpY are world vectors fixed in A
//
// d = pB - pA = xB + rB - xA - rA
// Cx = dot(perpX, d)
// Cy = dot(perpY, d)

// CdotX = dot(d, cross(wA, perpX)) + dot(perpX, vB + cross(wB, rB) - vA - cross(wA, rA))
//      = -dot(perpX, vA) - dot(cross(d + rA, perpX), wA) + dot(perpX, vB) + dot(cross(rB, perpX), vB)
// Jx = [-perpX, -cross(d + rA, perpX), perpX, cross(rB, perpX)]
// similar for perpY
//
// Simplification dropping dot(d, cross(wA, perpX)) (todo needs testing)
// CdotXs = dot(perpX, vB + cross(wB, rB) - vA - cross(wA, rA))
// Jxs = [-perpX, -cross(rA, perpX), perpX, cross(rB, perpX)]

// Motor/limit/spring linear constraint
// axis is the world joint axis fixed in A

// C = dot(axis, d)
// Cdot = dot(d, cross(wA, axis)) + dot(axis, vB + cross(wB, rB) - vA - cross(wA, rA))
// Cdot = -dot(axis, vA) - dot(cross(d + rA, axis), wA) + dot(axis, vB) + dot(cross(rB, axis), vB)
// J = [-axis -cross(d + rA, axis) axis cross(rB, axis)]
//
// Simplified (todo needs testing)
// Cdot = -dot(axis, vA) - dot(cross(rA, axis), wA) + dot(axis, vB) + dot(cross(rB, axis), vB)
// J = [-axis -cross(rA, axis) axis cross(rB, axis)]

// Predictive limit is applied even when the limit is not active.
// Prevents a constraint speed that can lead to a constraint error in one time step.
// Want C2 = C1 + h * Cdot >= 0
// Or:
// Cdot + C1/h >= 0
// I do not apply a negative constraint error because that is handled in position correction.
// So:
// Cdot + max(C1, 0)/h >= 0

pub export fn b3PrismaticJoint_EnableLimit(jointId: c.b3JointId, enableLimit: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointEnableLimit", .{ jointId, enableLimit });
    const joint = &util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint;
    if (enableLimit != joint.enableLimit) {
        joint.lowerImpulse = 0.0;
        joint.upperImpulse = 0.0;
    }
    joint.enableLimit = enableLimit;
}

pub export fn b3PrismaticJoint_IsLimitEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.enableLimit;
}

pub export fn b3PrismaticJoint_GetLowerLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.lowerTranslation;
}

pub export fn b3PrismaticJoint_GetUpperLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.upperTranslation;
}

pub export fn b3PrismaticJoint_SetLimits(jointId: c.b3JointId, lower: f32, upper: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(lower), "b3IsValidFloat( lower )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(upper), "b3IsValidFloat( upper )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointSetLimits", .{ jointId, lower, upper });
    const lowerAngle = c.b3MinFloat(lower, upper);
    const upperAngle = c.b3MaxFloat(lower, upper);

    const joint = &util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint;
    joint.lowerTranslation = lowerAngle;
    joint.upperTranslation = upperAngle;
}

pub export fn b3PrismaticJoint_GetTranslation(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_prismaticJoint);
    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformB = c.b3GetBodyTransform(world, sim.bodyIdB);

    var jointAxis = c.b3RotateVector(sim.localFrameA.q, c.b3Vec3_axisX);
    jointAxis = c.b3RotateVector(transformA.q, jointAxis);

    const anchorA = c.b3RotateVector(transformA.q, sim.localFrameA.p);
    const anchorB = c.b3RotateVector(transformB.q, sim.localFrameB.p);
    const d = c.b3Add(c.b3SubPos(transformB.p, transformA.p), c.b3Sub(anchorB, anchorA));
    return c.b3Dot(d, jointAxis);
}

pub export fn b3PrismaticJoint_EnableSpring(jointId: c.b3JointId, enableSpring: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointEnableSpring", .{ jointId, enableSpring });
    const joint = &util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint;
    if (enableSpring != joint.enableSpring) {
        joint.springImpulse = 0.0;
    }
    joint.enableSpring = enableSpring;
}

pub export fn b3PrismaticJoint_IsSpringEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.enableSpring;
}

pub export fn b3PrismaticJoint_SetTargetTranslation(jointId: c.b3JointId, targetTranslation: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(targetTranslation), "b3IsValidFloat( targetTranslation )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointSetTargetTranslation", .{ jointId, targetTranslation });
    util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.targetTranslation = targetTranslation;
}

pub export fn b3PrismaticJoint_GetTargetTranslation(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.targetTranslation;
}

pub export fn b3PrismaticJoint_SetSpringHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointSetSpringHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.hertz = hertz;
}

pub export fn b3PrismaticJoint_GetSpringHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.hertz;
}

pub export fn b3PrismaticJoint_SetSpringDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointSetSpringDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.dampingRatio = dampingRatio;
}

pub export fn b3PrismaticJoint_GetSpringDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.dampingRatio;
}

pub export fn b3PrismaticJoint_EnableMotor(jointId: c.b3JointId, enableMotor: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointEnableMotor", .{ jointId, enableMotor });
    const joint = &util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint;
    if (enableMotor != joint.enableMotor) {
        joint.motorImpulse = 0.0;
    }
    joint.enableMotor = enableMotor;
}

pub export fn b3PrismaticJoint_IsMotorEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.enableMotor;
}

pub export fn b3PrismaticJoint_SetMotorSpeed(jointId: c.b3JointId, motorSpeed: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(motorSpeed), "b3IsValidFloat( motorSpeed )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointSetMotorSpeed", .{ jointId, motorSpeed });
    util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.motorSpeed = motorSpeed;
}

pub export fn b3PrismaticJoint_GetMotorSpeed(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.motorSpeed;
}

pub export fn b3PrismaticJoint_SetMaxMotorForce(jointId: c.b3JointId, maxForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxForce) and maxForce >= 0.0, "b3IsValidFloat( maxForce ) && maxForce >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PrismaticJointSetMaxMotorForce", .{ jointId, maxForce });
    util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.maxMotorForce = maxForce;
}

pub export fn b3PrismaticJoint_GetMaxMotorForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.maxMotorForce;
}

pub export fn b3PrismaticJoint_GetMotorForce(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return world.inv_h * util.sim(jointId, c.b3_prismaticJoint).unnamed_0.prismaticJoint.motorImpulse;
}

pub export fn b3PrismaticJoint_GetSpeed(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_prismaticJoint);

    const bodyA = array.get(&world.bodies, sim.bodyIdA);
    const bodyB = array.get(&world.bodies, sim.bodyIdB);
    const bodySimA: *c.b3BodySim = c.b3GetBodySim(world, bodyA);
    const bodySimB: *c.b3BodySim = c.b3GetBodySim(world, bodyB);
    const stateA: ?*c.b3BodyState = c.b3GetBodyState(world, bodyA);
    const stateB: ?*c.b3BodyState = c.b3GetBodyState(world, bodyB);

    const qA = bodySimA.transform.q;
    const qB = bodySimB.transform.q;

    const axisA = c.b3RotateVector(qA, c.b3RotateVector(sim.localFrameA.q, c.b3Vec3_axisX));
    const rA = c.b3RotateVector(qA, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    const rB = c.b3RotateVector(qB, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    // Difference the centers in double so the speed stays exact far from the origin.
    const d = c.b3Add(c.b3SubPos(bodySimB.center, bodySimA.center), c.b3Sub(rB, rA));

    const vA = if (stateA) |s| s.linearVelocity else c.b3Vec3_zero;
    const vB = if (stateB) |s| s.linearVelocity else c.b3Vec3_zero;
    const wA = if (stateA) |s| s.angularVelocity else c.b3Vec3_zero;
    const wB = if (stateB) |s| s.angularVelocity else c.b3Vec3_zero;

    const vRel = c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), c.b3Add(vA, c.b3Cross(wA, rA)));

    // The axis moves with body A, so account for its rotation.
    return c.b3Dot(d, c.b3Cross(wA, axisA)) + c.b3Dot(axisA, vRel);
}

pub export fn b3GetPrismaticJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const joint = &sim.unnamed_0.prismaticJoint;

    // impulse in joint space
    const impulse = c.b3Vec3{
        .x = joint.motorImpulse + joint.lowerImpulse - joint.upperImpulse + joint.springImpulse,
        .y = joint.perpImpulse.x,
        .z = joint.perpImpulse.y,
    };

    // convert impulse to force
    var force = c.b3MulSV(world.inv_h, impulse);

    // convert to body space
    force = c.b3RotateVector(sim.localFrameA.q, force);

    // convert to world space
    force = c.b3RotateVector(transformA.q, force);
    return force;
}

pub export fn b3GetPrismaticJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h, sim.unnamed_0.prismaticJoint.angularImpulse);
}

pub export fn b3PreparePrismaticJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_prismaticJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    sim.invMassA = bodySimA.invMass;
    sim.invMassB = bodySimB.invMass;
    sim.invIA = bodySimA.invInertiaWorld;
    sim.invIB = bodySimB.invInertiaWorld;

    const invInertiaSum = c.b3AddMM(sim.invIA, sim.invIB);
    sim.fixedRotation = c.b3Det(invInertiaSum) < 1000.0 * c.FLT_MIN;

    const joint = &sim.unnamed_0.prismaticJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);
    joint.rotationMass = c.b3InvertMatrix(invInertiaSum);

    // Initial joint axes in world space
    const matrixA = c.b3MakeMatrixFromQuat(joint.frameA.q);
    joint.jointAxis = matrixA.cx;
    joint.perpAxisY = matrixA.cy;
    joint.perpAxisZ = matrixA.cz;

    joint.springSoftness = c.b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);

    if (context.enableWarmStarting == false) {
        joint.perpImpulse = .{ .x = 0.0, .y = 0.0 };
        joint.angularImpulse = .{ .x = 0.0, .y = 0.0, .z = 0.0 };
        joint.motorImpulse = 0.0;
        joint.springImpulse = 0.0;
        joint.lowerImpulse = 0.0;
        joint.upperImpulse = 0.0;
    } else if (sim.fixedRotation) {
        joint.angularImpulse = c.b3Vec3_zero;
    }
}

pub export fn b3WarmStartPrismaticJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_prismaticJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.prismaticJoint;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    // todo make this code and the wheel joint more similar

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);
    const d = c.b3Add(c.b3Add(c.b3Sub(stateB.deltaPosition, stateA.deltaPosition), joint.deltaCenter), c.b3Sub(rB, rA));
    const jointAxis = c.b3RotateVector(stateA.deltaRotation, joint.jointAxis);
    const sAx = c.b3Cross(c.b3Add(rA, d), jointAxis);
    const sBx = c.b3Cross(rB, jointAxis);

    const perpY = c.b3RotateVector(stateA.deltaRotation, joint.perpAxisY);
    const perpZ = c.b3RotateVector(stateA.deltaRotation, joint.perpAxisZ);
    const sAy = c.b3Cross(c.b3Add(rA, d), perpY);
    const sBy = c.b3Cross(rB, perpY);
    const sAz = c.b3Cross(c.b3Add(rA, d), perpZ);
    const sBz = c.b3Cross(rB, perpZ);

    const axialImpulse = joint.springImpulse + joint.motorImpulse + joint.lowerImpulse - joint.upperImpulse;
    const perpImpulse = joint.perpImpulse;

    const P = c.b3Blend3(axialImpulse, jointAxis, perpImpulse.x, perpY, perpImpulse.y, perpZ);
    const LA = c.b3Add(c.b3Blend3(axialImpulse, sAx, perpImpulse.x, sAy, perpImpulse.y, sAz), joint.angularImpulse);
    const LB = c.b3Add(c.b3Blend3(axialImpulse, sBx, perpImpulse.x, sBy, perpImpulse.y, sBz), joint.angularImpulse);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;
    vA = c.b3MulSub(vA, mA, P);
    wA = c.b3Sub(wA, c.b3MulMV(iA, LA));
    vB = c.b3MulAdd(vB, mB, P);
    wB = c.b3Add(wB, c.b3MulMV(iB, LB));

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3SolvePrismaticJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.prismaticJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const fixedRotation = sim.fixedRotation;
    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    const dcA = stateA.deltaPosition;
    const dcB = stateB.deltaPosition;
    const d = c.b3Add(c.b3Add(c.b3Sub(dcB, dcA), joint.deltaCenter), c.b3Sub(rB, rA));

    const jointAxis = c.b3RotateVector(stateA.deltaRotation, joint.jointAxis);
    const sAx = c.b3Cross(c.b3Add(rA, d), jointAxis);
    const sBx = c.b3Cross(rB, jointAxis);
    const jointTranslation = c.b3Dot(d, jointAxis);
    const targetTranslation = joint.targetTranslation;

    // The axial effective mass must be fresh to avoid divergence when the joint is stressed
    const ka = mA + mB + c.b3Dot(sAx, c.b3MulMV(iA, sAx)) + c.b3Dot(sBx, c.b3MulMV(iB, sBx));
    const axialMass: f32 = if (ka > 0.0) 1.0 / ka else 0.0;

    // Solve spring
    if (joint.enableSpring) {
        // Get the substep relative rotation
        const C = jointTranslation - targetTranslation;

        const bias = joint.springSoftness.biasRate * C;
        const massScale = joint.springSoftness.massScale;
        const impulseScale = joint.springSoftness.impulseScale;

        const vRel = c.b3Sub(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), vA), c.b3Cross(wA, c.b3Add(rA, d)));
        const cdot = c.b3Dot(vRel, jointAxis);
        const deltaImpulse = -massScale * axialMass * (cdot + bias) - impulseScale * joint.springImpulse;
        joint.springImpulse += deltaImpulse;

        const P = c.b3MulSV(deltaImpulse, jointAxis);
        const LA = c.b3MulSV(deltaImpulse, sAx);
        const LB = c.b3MulSV(deltaImpulse, sBx);

        vA = c.b3MulSub(vA, mA, P);
        wA = c.b3Sub(wA, c.b3MulMV(iA, LA));
        vB = c.b3MulAdd(vB, mB, P);
        wB = c.b3Add(wB, c.b3MulMV(iB, LB));
    }

    if (joint.enableMotor) {
        const vRel = c.b3Sub(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), vA), c.b3Cross(wA, c.b3Add(rA, d)));
        const cdot = c.b3Dot(vRel, jointAxis) - joint.motorSpeed;

        var deltaImpulse = -axialMass * cdot;
        var newImpulse = joint.motorImpulse + deltaImpulse;
        const maxImpulse = joint.maxMotorForce * context.h;
        newImpulse = c.b3ClampFloat(newImpulse, -maxImpulse, maxImpulse);
        deltaImpulse = newImpulse - joint.motorImpulse;
        joint.motorImpulse = newImpulse;

        const P = c.b3MulSV(deltaImpulse, jointAxis);
        const LA = c.b3MulSV(deltaImpulse, sAx);
        const LB = c.b3MulSV(deltaImpulse, sBx);

        vA = c.b3MulSub(vA, mA, P);
        wA = c.b3Sub(wA, c.b3MulMV(iA, LA));
        vB = c.b3MulAdd(vB, mB, P);
        wB = c.b3Add(wB, c.b3MulMV(iB, LB));
    }

    if (joint.enableLimit) {
        const speculativeDistance = 0.25 * (joint.upperTranslation - joint.lowerTranslation);

        // Lower limit
        {
            const C = jointTranslation - joint.lowerTranslation;

            if (C < speculativeDistance) {
                var bias: f32 = 0.0;
                var massScale: f32 = 1.0;
                var impulseScale: f32 = 0.0;
                if (C > 0.0) {
                    // speculation
                    bias = C * context.inv_h;
                } else if (useBias) {
                    bias = sim.constraintSoftness.biasRate * C;
                    massScale = sim.constraintSoftness.massScale;
                    impulseScale = sim.constraintSoftness.impulseScale;
                }

                const vRel = c.b3Sub(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), vA), c.b3Cross(wA, c.b3Add(rA, d)));
                const cdot = c.b3Dot(vRel, jointAxis);
                const oldImpulse = joint.lowerImpulse;
                var deltaImpulse = -massScale * axialMass * (cdot + bias) - impulseScale * oldImpulse;
                joint.lowerImpulse = c.b3MaxFloat(oldImpulse + deltaImpulse, 0.0);
                deltaImpulse = joint.lowerImpulse - oldImpulse;

                const P = c.b3MulSV(deltaImpulse, jointAxis);
                const LA = c.b3MulSV(deltaImpulse, sAx);
                const LB = c.b3MulSV(deltaImpulse, sBx);

                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, LA));
                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, LB));
            } else {
                joint.lowerImpulse = 0.0;
            }
        }

        // Upper limit
        {
            const C = joint.upperTranslation - jointTranslation;

            if (C < speculativeDistance) {
                var bias: f32 = 0.0;
                var massScale: f32 = 1.0;
                var impulseScale: f32 = 0.0;
                if (C > 0.0) {
                    // speculation
                    bias = C * context.inv_h;
                } else if (useBias) {
                    bias = sim.constraintSoftness.biasRate * C;
                    massScale = sim.constraintSoftness.massScale;
                    impulseScale = sim.constraintSoftness.impulseScale;
                }

                // sign flipped on Cdot
                const vRel = c.b3Sub(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), vA), c.b3Cross(wA, c.b3Add(rA, d)));
                const cdot = -c.b3Dot(vRel, jointAxis);
                const oldImpulse = joint.upperImpulse;
                const deltaImpulse = -massScale * axialMass * (cdot + bias) - impulseScale * oldImpulse;
                joint.upperImpulse = c.b3MaxFloat(oldImpulse + deltaImpulse, 0.0);

                // sign flipped on applied impulse
                const negDeltaImpulse = oldImpulse - joint.upperImpulse;
                const P = c.b3MulSV(negDeltaImpulse, jointAxis);
                const LA = c.b3MulSV(negDeltaImpulse, sAx);
                const LB = c.b3MulSV(negDeltaImpulse, sBx);

                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, LA));
                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, LB));
            } else {
                joint.upperImpulse = 0.0;
            }
        }
    }

    // Rotation constraint
    if (fixedRotation == false) {
        var bias = c.b3Vec3{ .x = 0.0, .y = 0.0, .z = 0.0 };
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;

        if (useBias) {
            const quatA = c.b3MulQuat(stateA.deltaRotation, joint.frameA.q);
            const quatB = c.b3MulQuat(stateB.deltaRotation, joint.frameB.q);

            const relQ = c.b3InvMulQuat(quatA, quatB);
            const targetQuat = c.b3Quat_identity;
            const deltaRotation = c.b3DeltaQuatToRotation(relQ, targetQuat);
            const C = c.b3Neg(c.b3RotateVector(quatA, deltaRotation));

            bias = c.b3MulSV(sim.constraintSoftness.biasRate, C);
            massScale = sim.constraintSoftness.massScale;
            impulseScale = sim.constraintSoftness.impulseScale;
        }

        const cdot = c.b3Sub(wB, wA);
        const impulse = c.b3Sub(c.b3MulSV(-massScale, c.b3MulMV(joint.rotationMass, c.b3Add(cdot, bias))), c.b3MulSV(impulseScale, joint.angularImpulse));
        joint.angularImpulse = c.b3Add(joint.angularImpulse, impulse);

        wA = c.b3Sub(wA, c.b3MulMV(iA, impulse));
        wB = c.b3Add(wB, c.b3MulMV(iB, impulse));
    }

    // Solve point-to-line constraint
    {
        const perpY = c.b3RotateVector(stateA.deltaRotation, joint.perpAxisY);
        const perpZ = c.b3RotateVector(stateA.deltaRotation, joint.perpAxisZ);

        var bias = c.b3Vec2{ .x = 0.0, .y = 0.0 };
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;
        if (useBias) {
            const C = c.b3Vec2{ .x = c.b3Dot(perpY, d), .y = c.b3Dot(perpZ, d) };
            bias = c.b3MulSV2(sim.constraintSoftness.biasRate, C);
            massScale = sim.constraintSoftness.massScale;
            impulseScale = sim.constraintSoftness.impulseScale;
        }

        const vRel = c.b3Sub(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), vA), c.b3Cross(wA, c.b3Add(rA, d)));
        const cdot = c.b3Vec2{ .x = c.b3Dot(perpY, vRel), .y = c.b3Dot(perpZ, vRel) };

        // K = [(1/mA + 1/mB) * eye(2) - skew(rA) * invIA * skew(rA) - skew(rB) * invIB * skew(rB)]
        // Jx = [-perpX, -cross(d + rA, perpX), perpX, cross(rB, perpX)]
        const sAy = c.b3Cross(c.b3Add(rA, d), perpY);
        const sBy = c.b3Cross(rB, perpY);
        const sAz = c.b3Cross(c.b3Add(rA, d), perpZ);
        const sBz = c.b3Cross(rB, perpZ);

        const kyy = mA + mB + c.b3Dot(sAy, c.b3MulMV(iA, sAy)) + c.b3Dot(sBy, c.b3MulMV(iB, sBy));
        const kyz = c.b3Dot(sAy, c.b3MulMV(iA, sAz)) + c.b3Dot(sBy, c.b3MulMV(iB, sBz));
        const kzz = mA + mB + c.b3Dot(sAz, c.b3MulMV(iA, sAz)) + c.b3Dot(sBz, c.b3MulMV(iB, sBz));

        const K = c.b3Matrix2{ .cx = .{ .x = kyy, .y = kyz }, .cy = .{ .x = kyz, .y = kzz } };

        const oldImpulse = joint.perpImpulse;
        const sol = c.b3Solve2(K, c.b3Add2(cdot, bias));
        const deltaImpulse = c.b3Sub2(c.b3MulSV2(-massScale, sol), c.b3MulSV2(impulseScale, oldImpulse));
        joint.perpImpulse = c.b3Add2(oldImpulse, deltaImpulse);

        const P = c.b3Blend2(deltaImpulse.x, perpY, deltaImpulse.y, perpZ);

        vA = c.b3MulSub(vA, mA, P);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Blend2(deltaImpulse.x, sAy, deltaImpulse.y, sAz)));
        vB = c.b3MulAdd(vB, mB, P);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Blend2(deltaImpulse.x, sBy, deltaImpulse.y, sBz)));
    }

    base.assert(c.b3IsValidVec3(vA));
    base.assert(c.b3IsValidVec3(wA));
    base.assert(c.b3IsValidVec3(vB));
    base.assert(c.b3IsValidVec3(wB));

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3DrawPrismaticJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    const frameA = c.b3MulWorldTransforms(transformA, sim.localFrameA);
    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);

    const R = c.b3MakeMatrixFromQuat(frameA.q);
    const axis = R.cx;
    const perpY = R.cy;
    const perpZ = R.cz;

    const s = 0.2 * scale;
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(s, perpY)), c.b3_colorGreen, draw.context);
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(s, perpZ)), c.b3_colorBlue, draw.context);

    const joint = &sim.unnamed_0.prismaticJoint;
    if (joint.enableLimit) {
        const p1 = c.b3OffsetPos(frameA.p, c.b3MulSV(joint.lowerTranslation, axis));
        const p2 = c.b3OffsetPos(frameA.p, c.b3MulSV(joint.upperTranslation, axis));
        draw.DrawSegmentFcn.?(p1, p2, c.b3_colorOrange, draw.context);
        draw.DrawPointFcn.?(p1, 10.0, c.b3_colorGreen, draw.context);
        draw.DrawPointFcn.?(p2, 10.0, c.b3_colorRed, draw.context);
    } else {
        const p1 = c.b3OffsetPos(frameA.p, c.b3MulSV(-0.5 * scale, axis));
        const p2 = c.b3OffsetPos(frameA.p, c.b3MulSV(0.5 * scale, axis));
        draw.DrawSegmentFcn.?(p1, p2, c.b3_colorOrange, draw.context);
    }

    draw.DrawPointFcn.?(frameB.p, 8.0, c.b3_colorViolet, draw.context);
}
