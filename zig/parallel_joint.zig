//! Port of src/parallel_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3ParallelJoint_SetSpringHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "ParallelJointSetSpringHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_parallelJoint).unnamed_0.parallelJoint.hertz = hertz;
}

pub export fn b3ParallelJoint_GetSpringHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_parallelJoint).unnamed_0.parallelJoint.hertz;
}

pub export fn b3ParallelJoint_SetSpringDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "ParallelJointSetSpringDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_parallelJoint).unnamed_0.parallelJoint.dampingRatio = dampingRatio;
}

pub export fn b3ParallelJoint_GetSpringDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_parallelJoint).unnamed_0.parallelJoint.dampingRatio;
}

pub export fn b3ParallelJoint_SetMaxTorque(jointId: c.b3JointId, maxForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxForce) and maxForce >= 0.0, "b3IsValidFloat( maxForce ) && maxForce >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "ParallelJointSetMaxTorque", .{ jointId, maxForce });
    util.sim(jointId, c.b3_parallelJoint).unnamed_0.parallelJoint.maxTorque = maxForce;
}

pub export fn b3ParallelJoint_GetMaxTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_parallelJoint).unnamed_0.parallelJoint.maxTorque;
}

pub export fn b3GetParallelJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const joint = &sim.unnamed_0.parallelJoint;
    const angularImpulse = c.b3Blend2(joint.perpImpulse.x, joint.perpAxisX, joint.perpImpulse.y, joint.perpAxisY);
    return c.b3MulSV(world.inv_h, angularImpulse);
}

pub export fn b3PrepareParallelJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_parallelJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    sim.invMassA = bodySimA.invMass;
    sim.invMassB = bodySimB.invMass;
    sim.invIA = bodySimA.invInertiaWorld;
    sim.invIB = bodySimB.invInertiaWorld;

    const invInertiaSum = c.b3AddMM(sim.invIA, sim.invIB);
    sim.fixedRotation = c.b3Det(invInertiaSum) < 1000.0 * c.FLT_MIN;

    const joint = &sim.unnamed_0.parallelJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    joint.quatA = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.quatB = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);

    var quatB = joint.quatB;
    if (c.b3DotQuat(joint.quatA, quatB) < 0.0) {
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(joint.quatA, quatB);

    // These are needed for warm starting
    joint.perpAxisX = c.b3MulSV(0.5, c.b3RotateVector(joint.quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisX), c.b3Cross(relQ.v, c.b3Vec3_axisX))));
    joint.perpAxisY = c.b3MulSV(0.5, c.b3RotateVector(joint.quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisY), c.b3Cross(relQ.v, c.b3Vec3_axisY))));

    joint.softness = c.b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);

    if (context.enableWarmStarting == false) {
        joint.perpImpulse = .{ .x = 0.0, .y = 0.0 };
    } else if (sim.fixedRotation or (joint.maxTorque > 0.0) == false) {
        joint.perpImpulse = .{ .x = 0.0, .y = 0.0 };
    }
}

pub export fn b3WarmStartParallelJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_parallelJoint);

    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.parallelJoint;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var wA = stateA.angularVelocity;
    var wB = stateB.angularVelocity;

    const angularImpulse = c.b3Blend2(joint.perpImpulse.x, joint.perpAxisX, joint.perpImpulse.y, joint.perpAxisY);

    wA = c.b3Sub(wA, c.b3MulMV(iA, angularImpulse));
    wB = c.b3Add(wB, c.b3MulMV(iB, angularImpulse));

    util.storeAngularVelocity(stateA, wA);
    util.storeAngularVelocity(stateB, wB);
}

pub export fn b3SolveParallelJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.parallelJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var wA = stateA.angularVelocity;
    var wB = stateB.angularVelocity;

    const fixedRotation = sim.fixedRotation;
    const quatA = c.b3MulQuat(stateA.deltaRotation, joint.quatA);
    var quatB = c.b3MulQuat(stateB.deltaRotation, joint.quatB);

    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        // this keeps the rotation angle in the range [-pi, pi]
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(quatA, quatB);

    if (fixedRotation == false and joint.maxTorque > 0.0) {
        const C = c.b3Vec2{ .x = relQ.v.x, .y = relQ.v.y };
        const bias = c.b3Vec2{ .x = joint.softness.biasRate * C.x, .y = joint.softness.biasRate * C.y };
        const massScale = joint.softness.massScale;
        const impulseScale = joint.softness.impulseScale;

        // Collinearity constraint as 2-by-2
        const perpAxisX = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisX), c.b3Cross(relQ.v, c.b3Vec3_axisX))));
        const perpAxisY = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisY), c.b3Cross(relQ.v, c.b3Vec3_axisY))));
        joint.perpAxisX = perpAxisX;
        joint.perpAxisY = perpAxisY;

        const invInertiaSum = c.b3AddMM(iA, iB);
        const kxx = c.b3Dot(perpAxisX, c.b3MulMV(invInertiaSum, perpAxisX));
        const kyy = c.b3Dot(perpAxisY, c.b3MulMV(invInertiaSum, perpAxisY));
        const kxy = c.b3Dot(perpAxisX, c.b3MulMV(invInertiaSum, perpAxisY));

        const k = c.b3Matrix2{ .cx = .{ .x = kxx, .y = kxy }, .cy = .{ .x = kxy, .y = kyy } };

        const wRel = c.b3Sub(wB, wA);
        const cdot = c.b3Vec2{ .x = c.b3Dot(wRel, perpAxisX), .y = c.b3Dot(wRel, perpAxisY) };

        const maxImpulse = context.h * joint.maxTorque;
        const oldImpulse = joint.perpImpulse;
        const cdotPlusBias = c.b3Vec2{ .x = cdot.x + bias.x, .y = cdot.y + bias.y };
        const sol = c.b3Solve2(k, cdotPlusBias);
        var deltaImpulse = c.b3Vec2{
            .x = -massScale * sol.x - impulseScale * oldImpulse.x,
            .y = -massScale * sol.y - impulseScale * oldImpulse.y,
        };
        joint.perpImpulse = .{ .x = oldImpulse.x + deltaImpulse.x, .y = oldImpulse.y + deltaImpulse.y };
        if (c.b3LengthSquared2(joint.perpImpulse) > maxImpulse * maxImpulse) {
            const s = maxImpulse / c.b3Length2(joint.perpImpulse);
            joint.perpImpulse = .{ .x = s * joint.perpImpulse.x, .y = s * joint.perpImpulse.y };
        }

        deltaImpulse = c.b3Sub2(joint.perpImpulse, oldImpulse);

        const angularImpulse = c.b3Blend2(deltaImpulse.x, perpAxisX, deltaImpulse.y, perpAxisY);
        wA = c.b3Sub(wA, c.b3MulMV(iA, angularImpulse));
        wB = c.b3Add(wB, c.b3MulMV(iB, angularImpulse));
    }

    util.storeAngularVelocity(stateA, wA);
    util.storeAngularVelocity(stateB, wB);
}

pub export fn b3DrawParallelJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    const length = 0.1 * scale;

    const frameA = c.b3MulWorldTransforms(transformA, sim.localFrameA);
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length, c.b3RotateVector(frameA.q, c.b3Vec3_axisZ))), c.b3_colorGreen, draw.context);

    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);
    draw.DrawSegmentFcn.?(frameB.p, c.b3OffsetPos(frameB.p, c.b3MulSV(length, c.b3RotateVector(frameB.q, c.b3Vec3_axisZ))), c.b3_colorBlue, draw.context);
}
