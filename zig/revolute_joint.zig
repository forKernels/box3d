//! Port of src/revolute_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

// Point-to-point linear constraint
// C = pB - pA
// Cdot = vB - vA
//      = vB + cross(wB, rB) - vA - cross(wA, rA)
// Cdot = J * v
// J = [-E -skew(rA) E skew(rB) ]
//
// K = J * invM * JT
//   = [(1/mA + 1/mB) * E - skew(rA) * invIA * skew(rA) - skew(rB) * invIB * skew(rB)]

// Perpendicularity constraint
// frameA = qA * localFrameA
// frameB = qB * localFrameB
// qRel = conj(frameA) * frameB
// C = [qRel.x; qRel.y]
// qRelDot = 0.5 * conj(frameA) * (wB - wA) * frameB
// Cdot = [qRelDot.x, qRelDot.y]
// Pulling out wB and wA
// sr = qRel.s
// vr = qRel.v
// Jx = 0.5 * rotate(frameA, sr * ex + cross(vr, ex))
// Jy = 0.5 * rotate(frameA, sr * ey + cross(vr, ey))

// Motor constraint
// Cdot = wB - wA
// J = [0 0 -E 0 0 E]
// K = invIA + invIB

pub export fn b3RevoluteJoint_EnableLimit(jointId: c.b3JointId, enableLimit: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointEnableLimit", .{ jointId, enableLimit });
    const joint = &util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint;
    if (enableLimit != joint.enableLimit) {
        joint.lowerImpulse = 0.0;
        joint.upperImpulse = 0.0;
    }
    joint.enableLimit = enableLimit;
}

pub export fn b3RevoluteJoint_IsLimitEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.enableLimit;
}

pub export fn b3RevoluteJoint_GetLowerLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.lowerAngle;
}

pub export fn b3RevoluteJoint_GetUpperLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.upperAngle;
}

pub export fn b3RevoluteJoint_SetLimits(jointId: c.b3JointId, lowerLimitRadians: f32, upperLimitRadians: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(lowerLimitRadians), "b3IsValidFloat( lowerLimitRadians )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(upperLimitRadians), "b3IsValidFloat( upperLimitRadians )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointSetLimits", .{ jointId, lowerLimitRadians, upperLimitRadians });

    const lowerAngle = c.b3MinFloat(lowerLimitRadians, upperLimitRadians);
    const upperAngle = c.b3MaxFloat(lowerLimitRadians, upperLimitRadians);

    const joint = &util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint;
    joint.lowerAngle = c.b3ClampFloat(lowerAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);
    joint.upperAngle = c.b3ClampFloat(upperAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);
}

pub export fn b3RevoluteJoint_GetAngle(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_revoluteJoint);
    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformB = c.b3GetBodyTransform(world, sim.bodyIdB);

    const quatA = c.b3MulQuat(transformA.q, sim.localFrameA.q);
    var quatB = c.b3MulQuat(transformB.q, sim.localFrameB.q);

    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        // this keeps the twist angle in the range [-pi, pi]
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(quatA, quatB);

    return util.twistAngle(relQ);
}

pub export fn b3RevoluteJoint_EnableSpring(jointId: c.b3JointId, enableSpring: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointEnableSpring", .{ jointId, enableSpring });
    const joint = &util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint;
    if (enableSpring != joint.enableSpring) {
        joint.springImpulse = 0.0;
    }
    joint.enableSpring = enableSpring;
}

pub export fn b3RevoluteJoint_IsSpringEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.enableSpring;
}

pub export fn b3RevoluteJoint_SetTargetAngle(jointId: c.b3JointId, targetRadians: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(targetRadians) and -c.B3_PI <= targetRadians and targetRadians <= c.B3_PI, "b3IsValidFloat( targetRadians ) && -B3_PI <= targetRadians && targetRadians <= B3_PI", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointSetTargetAngle", .{ jointId, targetRadians });
    util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.targetAngle = targetRadians;
}

pub export fn b3RevoluteJoint_GetTargetAngle(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.targetAngle;
}

pub export fn b3RevoluteJoint_SetSpringHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointSetSpringHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.hertz = hertz;
}

pub export fn b3RevoluteJoint_GetSpringHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.hertz;
}

pub export fn b3RevoluteJoint_SetSpringDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointSetSpringDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.dampingRatio = dampingRatio;
}

pub export fn b3RevoluteJoint_GetSpringDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.dampingRatio;
}

pub export fn b3RevoluteJoint_SetMaxSpringTorque(jointId: c.b3JointId, torque: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(torque) and torque >= 0.0, "b3IsValidFloat( torque ) && torque >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointSetMaxSpringTorque", .{ jointId, torque });
    util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.maxSpringTorque = torque;
}

pub export fn b3RevoluteJoint_GetMaxSpringTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.maxSpringTorque;
}

pub export fn b3RevoluteJoint_EnableMotor(jointId: c.b3JointId, enableMotor: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointEnableMotor", .{ jointId, enableMotor });
    const joint = &util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint;
    if (enableMotor != joint.enableMotor) {
        joint.motorImpulse = 0.0;
    }
    joint.enableMotor = enableMotor;
}

pub export fn b3RevoluteJoint_IsMotorEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.enableMotor;
}

pub export fn b3RevoluteJoint_SetMotorSpeed(jointId: c.b3JointId, motorSpeed: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(motorSpeed), "b3IsValidFloat( motorSpeed )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointSetMotorSpeed", .{ jointId, motorSpeed });
    util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.motorSpeed = motorSpeed;
}

pub export fn b3RevoluteJoint_GetMotorSpeed(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.motorSpeed;
}

pub export fn b3RevoluteJoint_SetMaxMotorTorque(jointId: c.b3JointId, maxForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxForce) and maxForce >= 0.0, "b3IsValidFloat( maxForce ) && maxForce >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "RevoluteJointSetMaxMotorTorque", .{ jointId, maxForce });
    util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.maxMotorTorque = maxForce;
}

pub export fn b3RevoluteJoint_GetMaxMotorTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.maxMotorTorque;
}

pub export fn b3RevoluteJoint_GetMotorTorque(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return world.inv_h * util.sim(jointId, c.b3_revoluteJoint).unnamed_0.revoluteJoint.motorImpulse;
}

pub export fn b3GetRevoluteJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h, sim.unnamed_0.revoluteJoint.linearImpulse);
}

pub export fn b3GetRevoluteJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const joint = &sim.unnamed_0.revoluteJoint;

    const axialImpulse = joint.springImpulse + joint.motorImpulse + joint.lowerImpulse - joint.upperImpulse;
    var angularImpulse = c.b3Add(c.b3MulSV(joint.perpImpulse.x, joint.perpAxisX), c.b3MulSV(joint.perpImpulse.y, joint.perpAxisY));
    angularImpulse = c.b3MulAdd(angularImpulse, axialImpulse, joint.rotationAxisZ);

    return c.b3MulSV(world.inv_h, angularImpulse);
}

pub export fn b3PrepareRevoluteJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_revoluteJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    sim.invMassA = bodySimA.invMass;
    sim.invMassB = bodySimB.invMass;
    sim.invIA = bodySimA.invInertiaWorld;
    sim.invIB = bodySimB.invInertiaWorld;

    const invInertiaSum = c.b3AddMM(sim.invIA, sim.invIB);
    sim.fixedRotation = c.b3Det(invInertiaSum) < 1000.0 * c.FLT_MIN;

    const joint = &sim.unnamed_0.revoluteJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    // Avoid round-off here as much as possible.
    // b3Vec3 pf = (xf.p - c) + rot(xf.q, f.p)
    // pf = xf.p - (xf.p + rot(xf.q, lc)) + rot(xf.q, f.p)
    // pf = rot(xf.q, f.p - lc)
    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);

    {
        // Rotation axis is the z-axis of body A.
        const rotationAxisZ = c.b3RotateVector(joint.frameA.q, c.b3Vec3_axisZ);
        const k = c.b3Dot(rotationAxisZ, c.b3MulMV(invInertiaSum, rotationAxisZ));
        joint.axialMass = if (k > 0.0) 1.0 / k else 0.0;
        joint.rotationAxisZ = rotationAxisZ;
    }

    var quatB = joint.frameB.q;
    if (c.b3DotQuat(joint.frameA.q, quatB) < 0.0) {
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(joint.frameA.q, quatB);

    // These are needed for warm starting
    joint.perpAxisX = c.b3MulSV(0.5, c.b3RotateVector(joint.frameA.q, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisX), c.b3Cross(relQ.v, c.b3Vec3_axisX))));
    joint.perpAxisY = c.b3MulSV(0.5, c.b3RotateVector(joint.frameA.q, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisY), c.b3Cross(relQ.v, c.b3Vec3_axisY))));

    joint.springSoftness = c.b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);

    if (context.enableWarmStarting == false) {
        joint.linearImpulse = c.b3Vec3_zero;
        joint.perpImpulse = .{ .x = 0.0, .y = 0.0 };
        joint.motorImpulse = 0.0;
        joint.springImpulse = 0.0;
        joint.lowerImpulse = 0.0;
        joint.upperImpulse = 0.0;
    } else if (sim.fixedRotation) {
        joint.perpImpulse = .{ .x = 0.0, .y = 0.0 };
        joint.motorImpulse = 0.0;
        joint.springImpulse = 0.0;
        joint.lowerImpulse = 0.0;
        joint.upperImpulse = 0.0;
    }
}

pub export fn b3WarmStartRevoluteJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_revoluteJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.revoluteJoint;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    const axialImpulse = joint.springImpulse + joint.motorImpulse + joint.lowerImpulse - joint.upperImpulse;
    var angularImpulse = c.b3Add(c.b3MulSV(joint.perpImpulse.x, joint.perpAxisX), c.b3MulSV(joint.perpImpulse.y, joint.perpAxisY));
    angularImpulse = c.b3MulAdd(angularImpulse, axialImpulse, joint.rotationAxisZ);

    vA = c.b3MulSub(vA, mA, joint.linearImpulse);
    wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Add(c.b3Cross(rA, joint.linearImpulse), angularImpulse)));

    vB = c.b3MulAdd(vB, mB, joint.linearImpulse);
    wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Add(c.b3Cross(rB, joint.linearImpulse), angularImpulse)));

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3SolveRevoluteJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.revoluteJoint;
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

    if (fixedRotation == false and (joint.enableSpring or joint.enableMotor or joint.enableLimit)) {
        const axis = joint.rotationAxisZ;
        const gA = c.b3MulMV(iA, axis);
        const gB = c.b3MulMV(iB, axis);
        const k = c.b3Dot(axis, c.b3Add(gA, gB));
        var axialCdot = c.b3Dot(c.b3Sub(wB, wA), axis);
        var axialImpulse: f32 = 0.0;

        // Solve spring
        if (joint.enableSpring) {
            // Get the substep relative rotation
            const targetAngle = joint.targetAngle;
            const angle = util.twistAngle(relQ);
            const C = c.b3UnwindAngle(angle - targetAngle);

            const bias = joint.springSoftness.biasRate * C;
            const massScale = joint.springSoftness.massScale;
            const impulseScale = joint.springSoftness.impulseScale;

            const maxImpulse = context.h * joint.maxSpringTorque;
            const oldImpulse = joint.springImpulse;
            var deltaImpulse = -massScale * joint.axialMass * (axialCdot + bias) - impulseScale * oldImpulse;
            var newImpulse = oldImpulse + deltaImpulse;
            if (newImpulse < -maxImpulse or maxImpulse < newImpulse) {
                newImpulse = c.b3ClampFloat(newImpulse, -maxImpulse, maxImpulse);
                deltaImpulse = newImpulse - oldImpulse;
            }
            joint.springImpulse = newImpulse;

            axialCdot += k * deltaImpulse;
            axialImpulse += deltaImpulse;
        }

        if (joint.enableMotor) {
            const cdot = axialCdot - joint.motorSpeed;
            const oldImpulse = joint.motorImpulse;
            const maxImpulse = joint.maxMotorTorque * context.h;
            const deltaImpulse = c.b3ClampFloat(-joint.axialMass * cdot, -maxImpulse - oldImpulse, maxImpulse - oldImpulse);
            joint.motorImpulse = oldImpulse + deltaImpulse;

            axialCdot += k * deltaImpulse;
            axialImpulse += deltaImpulse;
        }

        if (joint.enableLimit) {
            const angle = util.twistAngle(relQ);

            // todo does an updated twist axis help?

            // Lower limit
            {
                const C = angle - joint.lowerAngle;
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

                const oldImpulse = joint.lowerImpulse;
                const deltaImpulse = c.b3MaxFloat(-massScale * joint.axialMass * (axialCdot + bias) - impulseScale * oldImpulse, -oldImpulse);
                joint.lowerImpulse = oldImpulse + deltaImpulse;

                axialCdot += k * deltaImpulse;
                axialImpulse += deltaImpulse;
            }

            // Upper limit
            {
                const C = joint.upperAngle - angle;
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
                const cdot = -axialCdot;
                const oldImpulse = joint.upperImpulse;
                const deltaImpulse = c.b3MaxFloat(-massScale * joint.axialMass * (cdot + bias) - impulseScale * oldImpulse, -oldImpulse);
                joint.upperImpulse = oldImpulse + deltaImpulse;

                // sign flipped on applied impulse
                axialImpulse -= deltaImpulse;
            }
        }

        wA = c.b3MulSub(wA, axialImpulse, gA);
        wB = c.b3MulAdd(wB, axialImpulse, gB);
    }

    // Collinearity constraint
    if (fixedRotation == false) {
        var bias = c.b3Vec2{ .x = 0.0, .y = 0.0 };
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;

        if (useBias) {
            const C = c.b3Vec2{ .x = relQ.v.x, .y = relQ.v.y };
            bias = c.b3MulSV2(sim.constraintSoftness.biasRate, C);
            massScale = sim.constraintSoftness.massScale;
            impulseScale = sim.constraintSoftness.impulseScale;
        }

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
        const oldImpulse = joint.perpImpulse;
        const solution = c.b3Solve2(k, c.b3Add2(cdot, bias));
        const deltaImpulse = c.b3Sub2(c.b3MulSV2(-massScale, solution), c.b3MulSV2(impulseScale, oldImpulse));
        joint.perpImpulse = c.b3Add2(joint.perpImpulse, deltaImpulse);

        const angularImpulse = c.b3Add(c.b3MulSV(deltaImpulse.x, perpAxisX), c.b3MulSV(deltaImpulse.y, perpAxisY));
        wA = c.b3Sub(wA, c.b3MulMV(iA, angularImpulse));
        wB = c.b3Add(wB, c.b3MulMV(iB, angularImpulse));
    }

    // Solve point-to-point constraint
    {
        const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
        const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

        const cdot = c.b3Sub(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), vA), c.b3Cross(wA, rA));

        var bias = c.b3Vec3_zero;
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;
        if (useBias) {
            const dcA = stateA.deltaPosition;
            const dcB = stateB.deltaPosition;

            const separation = c.b3Add(c.b3Add(c.b3Sub(dcB, dcA), c.b3Sub(rB, rA)), joint.deltaCenter);

            bias = c.b3MulSV(sim.constraintSoftness.biasRate, separation);
            massScale = sim.constraintSoftness.massScale;
            impulseScale = sim.constraintSoftness.impulseScale;
        }

        const b = c.b3SolvePointConstraint(mA, mB, sim.invIA, sim.invIB, rA, rB, c.b3Add(cdot, bias));

        const impulse = c.b3Sub(c.b3MulSV(-massScale, b), c.b3MulSV(impulseScale, joint.linearImpulse));
        joint.linearImpulse = c.b3Add(joint.linearImpulse, impulse);

        vA = c.b3MulSub(vA, mA, impulse);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, impulse)));
        vB = c.b3MulAdd(vB, mB, impulse);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, impulse)));
    }

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3DrawRevoluteJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    const frameA = c.b3MulWorldTransforms(transformA, sim.localFrameA);

    const length1 = 0.1 * scale;
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length1, c.b3RotateVector(frameA.q, c.b3Vec3_axisX))), c.b3_colorRed, draw.context);
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length1, c.b3RotateVector(frameA.q, c.b3Vec3_axisY))), c.b3_colorGreen, draw.context);
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length1, c.b3RotateVector(frameA.q, c.b3Vec3_axisZ))), c.b3_colorBlue, draw.context);

    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);

    const joint = &sim.unnamed_0.revoluteJoint;
    const sliceCount = 16;

    // Twist limit
    if (joint.enableLimit) {
        const quatA = frameA.q;
        var quatB = frameB.q;

        if (c.b3DotQuat(quatA, quatB) < 0.0) {
            // this keeps the twist angle in the range [-pi, pi]
            quatB = c.b3NegateQuat(quatB);
        }

        const relQ = c.b3InvMulQuat(quatA, quatB);

        const wedgeRadius = 0.2 * scale;
        for (0..sliceCount) |index| {
            const t1 = @as(f32, @floatFromInt(index + 0)) / @as(f32, sliceCount);
            const alpha1 = (1.0 - t1) * joint.lowerAngle + t1 * joint.upperAngle;
            const t2 = @as(f32, @floatFromInt(index + 1)) / @as(f32, sliceCount);
            const alpha2 = (1.0 - t2) * joint.lowerAngle + t2 * joint.upperAngle;

            const vertex1 = c.b3Vec3{ .x = wedgeRadius * c.b3Cos(alpha1), .y = wedgeRadius * c.b3Sin(alpha1), .z = 0.0 };
            const vertex2 = c.b3Vec3{ .x = wedgeRadius * c.b3Cos(alpha2), .y = wedgeRadius * c.b3Sin(alpha2), .z = 0.0 };

            if (index == 0) {
                draw.DrawSegmentFcn.?(frameA.p, c.b3TransformWorldPoint(frameA, vertex1), c.b3_colorCyan, draw.context);
            }

            if (index == sliceCount - 1) {
                draw.DrawSegmentFcn.?(c.b3TransformWorldPoint(frameA, vertex2), frameA.p, c.b3_colorCyan, draw.context);
            }
            draw.DrawSegmentFcn.?(c.b3TransformWorldPoint(frameA, vertex1), c.b3TransformWorldPoint(frameA, vertex2), c.b3_colorCyan, draw.context);
        }

        const twistAngle = util.twistAngle(relQ);
        const p2 = c.b3Vec3{ .x = wedgeRadius * c.b3Cos(twistAngle), .y = wedgeRadius * c.b3Sin(twistAngle), .z = 0.0 };
        draw.DrawSegmentFcn.?(frameA.p, c.b3TransformWorldPoint(frameA, p2), c.b3_colorYellow, draw.context);
    }
}
