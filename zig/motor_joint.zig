//! Port of src/motor_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3MotorJoint_SetLinearVelocity(jointId: c.b3JointId, velocity: c.b3Vec3) void {
    if (!util.checkInput(c.b3IsValidVec3(velocity), "b3IsValidVec3( velocity )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetLinearVelocity", .{ jointId, velocity });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.linearVelocity = velocity;
}

pub export fn b3MotorJoint_GetLinearVelocity(jointId: c.b3JointId) c.b3Vec3 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.linearVelocity;
}

pub export fn b3MotorJoint_SetAngularVelocity(jointId: c.b3JointId, velocity: c.b3Vec3) void {
    if (!util.checkInput(c.b3IsValidVec3(velocity), "b3IsValidVec3( velocity )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetAngularVelocity", .{ jointId, velocity });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.angularVelocity = velocity;
}

pub export fn b3MotorJoint_GetAngularVelocity(jointId: c.b3JointId) c.b3Vec3 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.angularVelocity;
}

pub export fn b3MotorJoint_SetMaxVelocityTorque(jointId: c.b3JointId, maxTorque: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxTorque), "b3IsValidFloat( maxTorque )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetMaxVelocityTorque", .{ jointId, maxTorque });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxVelocityTorque = maxTorque;
}

pub export fn b3MotorJoint_GetMaxVelocityTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxVelocityTorque;
}

pub export fn b3MotorJoint_SetMaxVelocityForce(jointId: c.b3JointId, maxForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxForce), "b3IsValidFloat( maxForce )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetMaxVelocityForce", .{ jointId, maxForce });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxVelocityForce = maxForce;
}

pub export fn b3MotorJoint_GetMaxVelocityForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxVelocityForce;
}

pub export fn b3MotorJoint_SetLinearHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz), "b3IsValidFloat( hertz )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetLinearHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.linearHertz = hertz;
}

pub export fn b3MotorJoint_GetLinearHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.linearHertz;
}

pub export fn b3MotorJoint_SetLinearDampingRatio(jointId: c.b3JointId, damping: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(damping), "b3IsValidFloat( damping )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetLinearDampingRatio", .{ jointId, damping });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.linearDampingRatio = damping;
}

pub export fn b3MotorJoint_GetLinearDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.linearDampingRatio;
}

pub export fn b3MotorJoint_SetAngularHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz), "b3IsValidFloat( hertz )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetAngularHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.angularHertz = hertz;
}

pub export fn b3MotorJoint_GetAngularHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.angularHertz;
}

pub export fn b3MotorJoint_SetAngularDampingRatio(jointId: c.b3JointId, damping: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(damping), "b3IsValidFloat( damping )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetAngularDampingRatio", .{ jointId, damping });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.angularDampingRatio = damping;
}

pub export fn b3MotorJoint_GetAngularDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.angularDampingRatio;
}

pub export fn b3MotorJoint_SetMaxSpringForce(jointId: c.b3JointId, maxForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxForce), "b3IsValidFloat( maxForce )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetMaxSpringForce", .{ jointId, maxForce });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxSpringForce = c.b3MaxFloat(0.0, maxForce);
}

pub export fn b3MotorJoint_GetMaxSpringForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxSpringForce;
}

pub export fn b3MotorJoint_SetMaxSpringTorque(jointId: c.b3JointId, maxTorque: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxTorque), "b3IsValidFloat( maxTorque )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotorJointSetMaxSpringTorque", .{ jointId, maxTorque });
    util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxSpringTorque = c.b3MaxFloat(0.0, maxTorque);
}

pub export fn b3MotorJoint_GetMaxSpringTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_motorJoint).unnamed_0.motorJoint.maxSpringTorque;
}

pub export fn b3GetMotorJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h, c.b3Add(sim.unnamed_0.motorJoint.linearVelocityImpulse, sim.unnamed_0.motorJoint.linearSpringImpulse));
}

pub export fn b3GetMotorJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h, c.b3Add(sim.unnamed_0.motorJoint.angularVelocityImpulse, sim.unnamed_0.motorJoint.angularSpringImpulse));
}

// Point-to-point constraint
// C = p2 - p1
// Cdot = v2 - v1
//      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
// J = [-I -r1_skew I r2_skew ]
// Identity used:
// w k % (rx i + ry j) = w * (-ry i + rx j)

// Angle constraint
// C = angle2 - angle1 - referenceAngle
// Cdot = w2 - w1
// J = [0 0 -1 0 0 1]
// K = invI1 + invI2

pub export fn b3PrepareMotorJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_motorJoint);

    // chase body id to the solver set where the body lives
    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    sim.invMassA = bodySimA.invMass;
    sim.invMassB = bodySimB.invMass;
    sim.invIA = bodySimA.invInertiaWorld;
    sim.invIB = bodySimB.invInertiaWorld;

    const invInertiaSum = c.b3AddMM(sim.invIA, sim.invIB);
    sim.fixedRotation = c.b3Det(invInertiaSum) < 1000.0 * c.FLT_MIN;

    const joint = &sim.unnamed_0.motorJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    // Compute the initial center delta. Incremental position updates are relative to this.
    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);

    joint.linearSpring = c.b3MakeSoft(joint.linearHertz, joint.linearDampingRatio, context.h);
    joint.angularSpring = c.b3MakeSoft(joint.angularHertz, joint.angularDampingRatio, context.h);

    joint.angularMass = c.b3InvertMatrix(invInertiaSum);

    if (context.enableWarmStarting == false) {
        joint.linearVelocityImpulse = c.b3Vec3_zero;
        joint.angularVelocityImpulse = c.b3Vec3_zero;
        joint.linearSpringImpulse = c.b3Vec3_zero;
        joint.angularSpringImpulse = c.b3Vec3_zero;
    } else {
        // Clear impulses when features are disabled.
        if ((joint.maxSpringForce > 0.0 and joint.linearHertz > 0.0) == false) {
            joint.linearSpringImpulse = c.b3Vec3_zero;
        }

        if ((joint.maxVelocityForce > 0.0) == false) {
            joint.linearVelocityImpulse = c.b3Vec3_zero;
        }

        if (sim.fixedRotation or (joint.maxSpringTorque > 0.0 and joint.angularHertz > 0.0) == false) {
            joint.angularSpringImpulse = c.b3Vec3_zero;
        }

        if (sim.fixedRotation or (joint.maxVelocityTorque > 0.0) == false) {
            joint.angularVelocityImpulse = c.b3Vec3_zero;
        }
    }
}

pub export fn b3WarmStartMotorJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_motorJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    const joint = &sim.unnamed_0.motorJoint;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    const linearImpulse = c.b3Add(joint.linearVelocityImpulse, joint.linearSpringImpulse);
    const angularImpulse = c.b3Add(joint.angularVelocityImpulse, joint.angularSpringImpulse);

    util.storeVelocity(
        stateA,
        c.b3MulSub(stateA.linearVelocity, mA, linearImpulse),
        c.b3Sub(stateA.angularVelocity, c.b3MulMV(iA, c.b3Add(c.b3Cross(rA, linearImpulse), angularImpulse))),
    );
    util.storeVelocity(
        stateB,
        c.b3MulAdd(stateB.linearVelocity, mB, linearImpulse),
        c.b3Add(stateB.angularVelocity, c.b3MulMV(iB, c.b3Add(c.b3Cross(rB, linearImpulse), angularImpulse))),
    );
}

pub export fn b3SolveMotorJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_motorJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.motorJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const quatA = c.b3MulQuat(stateA.deltaRotation, joint.frameA.q);
    var quatB = c.b3MulQuat(stateB.deltaRotation, joint.frameB.q);

    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        // this keeps the rotation angle in the range [-pi, pi]
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(quatA, quatB);

    // angular spring
    if (joint.maxSpringTorque > 0.0 and joint.angularHertz > 0.0) {
        const targetQuat = c.b3Quat_identity;
        const deltaRotation = c.b3DeltaQuatToRotation(relQ, targetQuat);
        const C = c.b3Neg(c.b3RotateVector(quatA, deltaRotation));

        const bias = c.b3MulSV(joint.angularSpring.biasRate, C);
        const massScale = joint.angularSpring.massScale;
        const impulseScale = joint.angularSpring.impulseScale;

        const cdot = c.b3Sub(wB, wA);

        const maxImpulse = context.h * joint.maxSpringTorque;
        const oldImpulse = joint.angularSpringImpulse;
        var impulse = c.b3MulSub(c.b3MulSV(-massScale, c.b3MulMV(joint.angularMass, c.b3Add(cdot, bias))), impulseScale, oldImpulse);
        joint.angularSpringImpulse = c.b3Add(oldImpulse, impulse);
        if (c.b3LengthSquared(joint.angularSpringImpulse) > maxImpulse * maxImpulse) {
            joint.angularSpringImpulse = c.b3MulSV(maxImpulse, c.b3Normalize(joint.angularSpringImpulse));
        }
        impulse = c.b3Sub(joint.angularSpringImpulse, oldImpulse);

        wA = c.b3Sub(wA, c.b3MulMV(iA, impulse));
        wB = c.b3Add(wB, c.b3MulMV(iB, impulse));
    }

    // angular velocity
    if (joint.maxVelocityTorque > 0.0) {
        const cdot = c.b3Sub(c.b3Sub(wB, wA), joint.angularVelocity);
        var impulse = c.b3Neg(c.b3MulMV(joint.angularMass, cdot));

        const maxImpulse = context.h * joint.maxVelocityTorque;
        const oldImpulse = joint.angularVelocityImpulse;
        joint.angularVelocityImpulse = c.b3Add(oldImpulse, impulse);
        if (c.b3LengthSquared(joint.angularVelocityImpulse) > maxImpulse * maxImpulse) {
            joint.angularVelocityImpulse = c.b3MulSV(maxImpulse, c.b3Normalize(joint.angularVelocityImpulse));
        }
        impulse = c.b3Sub(joint.angularVelocityImpulse, oldImpulse);

        wA = c.b3Sub(wA, c.b3MulMV(iA, impulse));
        wB = c.b3Add(wB, c.b3MulMV(iB, impulse));
    }

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    // linear spring
    if (joint.maxSpringForce > 0.0 and joint.linearHertz > 0.0) {
        const dcA = stateA.deltaPosition;
        const dcB = stateB.deltaPosition;
        const C = c.b3Add(c.b3Add(c.b3Sub(dcB, dcA), c.b3Sub(rB, rA)), joint.deltaCenter);

        const bias = c.b3MulSV(joint.linearSpring.biasRate, C);
        const massScale = joint.linearSpring.massScale;
        const impulseScale = joint.linearSpring.impulseScale;

        const cdot = c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), c.b3Add(vA, c.b3Cross(wA, rA)));

        const b = c.b3SolvePointConstraint(mA, mB, sim.invIA, sim.invIB, rA, rB, c.b3Add(cdot, bias));

        const oldImpulse = joint.linearSpringImpulse;
        var impulse = c.b3MulSub(c.b3MulSV(-massScale, b), impulseScale, oldImpulse);
        const maxImpulse = context.h * joint.maxSpringForce;
        joint.linearSpringImpulse = c.b3Add(joint.linearSpringImpulse, impulse);

        if (c.b3LengthSquared(joint.linearSpringImpulse) > maxImpulse * maxImpulse) {
            joint.linearSpringImpulse = c.b3MulSV(maxImpulse, c.b3Normalize(joint.linearSpringImpulse));
        }

        impulse = c.b3Sub(joint.linearSpringImpulse, oldImpulse);

        vA = c.b3MulSub(vA, mA, impulse);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, impulse)));
        vB = c.b3MulAdd(vB, mB, impulse);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, impulse)));
    }

    // linear velocity
    if (joint.maxVelocityForce > 0.0) {
        var cdot = c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), c.b3Add(vA, c.b3Cross(wA, rA)));
        cdot = c.b3Sub(cdot, joint.linearVelocity);

        const b = c.b3SolvePointConstraint(mA, mB, sim.invIA, sim.invIB, rA, rB, cdot);
        var impulse = c.b3Neg(b);

        const oldImpulse = joint.linearVelocityImpulse;
        const maxImpulse = context.h * joint.maxVelocityForce;
        joint.linearVelocityImpulse = c.b3Add(joint.linearVelocityImpulse, impulse);

        if (c.b3LengthSquared(joint.linearVelocityImpulse) > maxImpulse * maxImpulse) {
            joint.linearVelocityImpulse = c.b3MulSV(maxImpulse, c.b3Normalize(joint.linearVelocityImpulse));
        }

        impulse = c.b3Sub(joint.linearVelocityImpulse, oldImpulse);

        vA = c.b3MulSub(vA, mA, impulse);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, impulse)));
        vB = c.b3MulAdd(vB, mB, impulse);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, impulse)));
    }

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}
