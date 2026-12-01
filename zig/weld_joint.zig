//! Port of src/weld_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3WeldJoint_SetLinearHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WeldJointSetLinearHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.linearHertz = hertz;
}

pub export fn b3WeldJoint_GetLinearHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.linearHertz;
}

pub export fn b3WeldJoint_SetLinearDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WeldJointSetLinearDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.linearDampingRatio = dampingRatio;
}

pub export fn b3WeldJoint_GetLinearDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.linearDampingRatio;
}

pub export fn b3WeldJoint_SetAngularHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WeldJointSetAngularHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.angularHertz = hertz;
}

pub export fn b3WeldJoint_GetAngularHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.angularHertz;
}

pub export fn b3WeldJoint_SetAngularDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WeldJointSetAngularDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.angularDampingRatio = dampingRatio;
}

pub export fn b3WeldJoint_GetAngularDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_weldJoint).unnamed_0.weldJoint.angularDampingRatio;
}

pub export fn b3GetWeldJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h, sim.unnamed_0.weldJoint.linearImpulse);
}

pub export fn b3GetWeldJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h, sim.unnamed_0.weldJoint.angularImpulse);
}

pub export fn b3PrepareWeldJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_weldJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    sim.invMassA = bodySimA.invMass;
    sim.invMassB = bodySimB.invMass;
    sim.invIA = bodySimA.invInertiaWorld;
    sim.invIB = bodySimB.invInertiaWorld;

    const invInertiaSum = c.b3AddMM(sim.invIA, sim.invIB);
    sim.fixedRotation = c.b3Det(invInertiaSum) < 1000.0 * c.FLT_MIN;

    const joint = &sim.unnamed_0.weldJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);
    joint.angularMass = c.b3InvertMatrix(invInertiaSum);

    joint.linearSpring = if (joint.linearHertz == 0.0)
        sim.constraintSoftness
    else
        c.b3MakeSoft(joint.linearHertz, joint.linearDampingRatio, context.h);

    joint.angularSpring = if (joint.angularHertz == 0.0)
        sim.constraintSoftness
    else
        c.b3MakeSoft(joint.angularHertz, joint.angularDampingRatio, context.h);

    if (context.enableWarmStarting == false) {
        joint.linearImpulse = c.b3Vec3_zero;
        joint.angularImpulse = c.b3Vec3_zero;
    } else if (sim.fixedRotation) {
        joint.angularImpulse = c.b3Vec3_zero;
    }
}

pub export fn b3WarmStartWeldJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_weldJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.weldJoint;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    vA = c.b3MulSub(vA, mA, joint.linearImpulse);
    wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Add(c.b3Cross(rA, joint.linearImpulse), joint.angularImpulse)));

    vB = c.b3MulAdd(vB, mB, joint.linearImpulse);
    wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Add(c.b3Cross(rB, joint.linearImpulse), joint.angularImpulse)));

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3SolveWeldJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.weldJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const fixedRotation = sim.fixedRotation;
    const quatA = c.b3MulQuat(stateA.deltaRotation, joint.frameA.q);
    var quatB = c.b3MulQuat(stateB.deltaRotation, joint.frameB.q);

    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        // this keeps the rotation angle in the range [-pi, pi]
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(quatA, quatB);

    // angular constraint
    if (fixedRotation == false) {
        var bias = c.b3Vec3_zero;
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;
        if (useBias or joint.angularHertz > 0.0) {
            const targetQuat = c.b3Quat_identity;
            const deltaRotation = c.b3DeltaQuatToRotation(relQ, targetQuat);
            const C = c.b3Neg(c.b3RotateVector(quatA, deltaRotation));

            bias = c.b3MulSV(joint.angularSpring.biasRate, C);
            massScale = joint.angularSpring.massScale;
            impulseScale = joint.angularSpring.impulseScale;
        }

        const cdot = c.b3Sub(wB, wA);
        const impulse = c.b3MulSub(c.b3MulSV(-massScale, c.b3MulMV(joint.angularMass, c.b3Add(cdot, bias))), impulseScale, joint.angularImpulse);
        joint.angularImpulse = c.b3Add(joint.angularImpulse, impulse);

        wA = c.b3Sub(wA, c.b3MulMV(iA, impulse));
        wB = c.b3Add(wB, c.b3MulMV(iB, impulse));
    }

    // linear constraint
    {
        const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
        const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

        const cdot = c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), c.b3Add(vA, c.b3Cross(wA, rA)));

        var bias = c.b3Vec3_zero;
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;
        if (useBias or joint.linearHertz > 0.0) {
            const dcA = stateA.deltaPosition;
            const dcB = stateB.deltaPosition;

            const separation = c.b3Add(c.b3Add(c.b3Sub(dcB, dcA), c.b3Sub(rB, rA)), joint.deltaCenter);

            bias = c.b3MulSV(joint.linearSpring.biasRate, separation);
            massScale = joint.linearSpring.massScale;
            impulseScale = joint.linearSpring.impulseScale;
        }

        const b = c.b3SolvePointConstraint(mA, mB, sim.invIA, sim.invIB, rA, rB, c.b3Add(cdot, bias));

        const impulse = c.b3MulSub(c.b3MulSV(-massScale, b), impulseScale, joint.linearImpulse);
        joint.linearImpulse = c.b3Add(joint.linearImpulse, impulse);

        vA = c.b3MulSub(vA, mA, impulse);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, impulse)));
        vB = c.b3MulAdd(vB, mB, impulse);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, impulse)));
    }

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3DrawWeldJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    const frameA = c.b3MulWorldTransforms(transformA, sim.localFrameA);
    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);

    const extents = c.b3Vec3{ .x = 0.1 * scale, .y = 0.05 * scale, .z = 0.025 * scale };
    draw.DrawBoxFcn.?(extents, frameA, c.b3_colorDarkOrange, draw.context);
    draw.DrawBoxFcn.?(extents, frameB, c.b3_colorDarkCyan, draw.context);
}
