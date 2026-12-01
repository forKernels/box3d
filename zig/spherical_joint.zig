//! Port of src/spherical_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3SphericalJoint_EnableConeLimit(jointId: c.b3JointId, enableLimit: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointEnableConeLimit", .{ jointId, enableLimit });
    const joint = &util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint;
    if (enableLimit != joint.enableConeLimit) {
        joint.swingImpulse = 0.0;
    }
    joint.enableConeLimit = enableLimit;
}

pub export fn b3SphericalJoint_IsConeLimitEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.enableConeLimit;
}

pub export fn b3SphericalJoint_GetConeLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.coneAngle;
}

pub export fn b3SphericalJoint_SetConeLimit(jointId: c.b3JointId, angleRadians: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(angleRadians) and 0.0 <= angleRadians and angleRadians <= 0.5 * c.B3_PI, "b3IsValidFloat( angleRadians ) && 0 <= angleRadians && angleRadians <= 0.5f * B3_PI", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointSetConeLimit", .{ jointId, angleRadians });
    util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.coneAngle = angleRadians;
}

pub export fn b3SphericalJoint_GetConeAngle(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_sphericalJoint);
    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformB = c.b3GetBodyTransform(world, sim.bodyIdB);

    const quatA = c.b3MulQuat(transformA.q, sim.localFrameA.q);
    var quatB = c.b3MulQuat(transformB.q, sim.localFrameB.q);

    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        // this keeps the swing angle in the range [0, pi]
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(quatA, quatB);

    return util.swingAngle(relQ);
}

pub export fn b3SphericalJoint_EnableTwistLimit(jointId: c.b3JointId, enableLimit: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointEnableTwistLimit", .{ jointId, enableLimit });
    const joint = &util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint;
    if (enableLimit != joint.enableTwistLimit) {
        joint.lowerTwistImpulse = 0.0;
        joint.upperTwistImpulse = 0.0;
    }
    joint.enableTwistLimit = enableLimit;
}

pub export fn b3SphericalJoint_IsTwistLimitEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.enableTwistLimit;
}

pub export fn b3SphericalJoint_GetLowerTwistLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.lowerTwistAngle;
}

pub export fn b3SphericalJoint_GetUpperTwistLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.upperTwistAngle;
}

pub export fn b3SphericalJoint_SetTwistLimits(jointId: c.b3JointId, lowerLimitRadians: f32, upperLimitRadians: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(lowerLimitRadians), "b3IsValidFloat( lowerLimitRadians )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(upperLimitRadians), "b3IsValidFloat( upperLimitRadians )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointSetTwistLimits", .{ jointId, lowerLimitRadians, upperLimitRadians });

    const lowerAngle = c.b3MinFloat(lowerLimitRadians, upperLimitRadians);
    const upperAngle = c.b3MaxFloat(lowerLimitRadians, upperLimitRadians);

    const joint = &util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint;
    joint.lowerTwistAngle = c.b3ClampFloat(lowerAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);
    joint.upperTwistAngle = c.b3ClampFloat(upperAngle, -0.99 * c.B3_PI, 0.99 * c.B3_PI);
}

pub export fn b3SphericalJoint_GetTwistAngle(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_sphericalJoint);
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

pub export fn b3SphericalJoint_EnableSpring(jointId: c.b3JointId, enableSpring: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointEnableSpring", .{ jointId, enableSpring });
    const joint = &util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint;
    if (enableSpring != joint.enableSpring) {
        joint.springImpulse = c.b3Vec3_zero;
    }
    joint.enableSpring = enableSpring;
}

pub export fn b3SphericalJoint_IsSpringEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.enableSpring;
}

pub export fn b3SphericalJoint_SetTargetRotation(jointId: c.b3JointId, targetRotation: c.b3Quat) void {
    if (!util.checkInput(c.b3IsValidQuat(targetRotation), "b3IsValidQuat( targetRotation )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointSetTargetRotation", .{ jointId, targetRotation });
    util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.targetRotation = targetRotation;
}

pub export fn b3SphericalJoint_GetTargetRotation(jointId: c.b3JointId) c.b3Quat {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.targetRotation;
}

pub export fn b3SphericalJoint_SetSpringHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointSetSpringHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.hertz = hertz;
}

pub export fn b3SphericalJoint_GetSpringHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.hertz;
}

pub export fn b3SphericalJoint_SetSpringDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointSetSpringDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.dampingRatio = dampingRatio;
}

pub export fn b3SphericalJoint_GetSpringDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.dampingRatio;
}

pub export fn b3SphericalJoint_EnableMotor(jointId: c.b3JointId, enableMotor: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointEnableMotor", .{ jointId, enableMotor });
    const joint = &util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint;
    if (enableMotor != joint.enableMotor) {
        joint.motorImpulse = c.b3Vec3_zero;
    }
    joint.enableMotor = enableMotor;
}

pub export fn b3SphericalJoint_IsMotorEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.enableMotor;
}

pub export fn b3SphericalJoint_SetMotorVelocity(jointId: c.b3JointId, motorVelocity: c.b3Vec3) void {
    if (!util.checkInput(c.b3IsValidVec3(motorVelocity), "b3IsValidVec3( motorVelocity )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointSetMotorVelocity", .{ jointId, motorVelocity });
    util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.motorVelocity = motorVelocity;
}

pub export fn b3SphericalJoint_GetMotorVelocity(jointId: c.b3JointId) c.b3Vec3 {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.motorVelocity;
}

pub export fn b3SphericalJoint_SetMaxMotorTorque(jointId: c.b3JointId, maxForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxForce) and maxForce >= 0.0, "b3IsValidFloat( maxForce ) && maxForce >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "SphericalJointSetMaxMotorTorque", .{ jointId, maxForce });
    util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.maxMotorTorque = maxForce;
}

pub export fn b3SphericalJoint_GetMaxMotorTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.maxMotorTorque;
}

pub export fn b3SphericalJoint_GetMotorTorque(jointId: c.b3JointId) c.b3Vec3 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return c.b3MulSV(world.inv_h, util.sim(jointId, c.b3_sphericalJoint).unnamed_0.sphericalJoint.motorImpulse);
}

pub export fn b3GetSphericalJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h, sim.unnamed_0.sphericalJoint.linearImpulse);
}

pub export fn b3GetSphericalJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const joint = &sim.unnamed_0.sphericalJoint;
    var impulse = c.b3Add(joint.springImpulse, joint.motorImpulse);
    impulse = c.b3MulSub(impulse, joint.swingImpulse, joint.swingAxis);
    impulse = c.b3MulAdd(impulse, joint.lowerTwistImpulse - joint.upperTwistImpulse, joint.twistJacobian);
    return c.b3MulSV(world.inv_h, impulse);
}

// Point-to-point constraint
// C = p2 - p1
// Cdot = v2 - v1
//      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
// J = [-I r1_skew I -r2_skew ]
// K = J * invM * transpose(J)
// transpose(skew(r)) = -skew(r)
// K = diag(1/m1 + 1/m2) - r1_skew * invI1 * r1_skew - r2_skew * invI2 * r2_skew

// r_skew = R * skew(r_local) * RT
// invI = R * invI_local * RT
// r_skew * invI * r_skew = R * skew(r_local) * RT * R * invI_local * RT * R * r_skew * RT
//                        = R * ( skew(r_local) * invI_local * skew(r_local) ) * RT

pub export fn b3PrepareSphericalJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_sphericalJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    sim.invMassA = bodySimA.invMass;
    sim.invMassB = bodySimB.invMass;
    sim.invIA = bodySimA.invInertiaWorld;
    sim.invIB = bodySimB.invInertiaWorld;

    const invInertiaSum = c.b3AddMM(sim.invIA, sim.invIB);
    sim.fixedRotation = c.b3Det(invInertiaSum) < 1000.0 * c.FLT_MIN;

    const joint = &sim.unnamed_0.sphericalJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);

    // Cone axis is the z-axis of body A.
    const coneAxis = c.b3RotateVector(joint.frameA.q, c.b3Vec3_axisZ);

    // Twist axis is the z-axis of body B.
    const twistAxis = c.b3RotateVector(joint.frameB.q, c.b3Vec3_axisZ);

    if (joint.enableConeLimit) {
        // Swing axis may be zero
        const swingAxis = c.b3Normalize(c.b3Cross(coneAxis, twistAxis));
        const k = c.b3Dot(swingAxis, c.b3MulMV(invInertiaSum, swingAxis));
        joint.swingMass = if (k > 0.0) 1.0 / k else 0.0;
        joint.swingAxis = swingAxis;
    }

    if (joint.enableTwistLimit) {
        const relQ = c.b3InvMulQuat(joint.frameA.q, joint.frameB.q);
        const tanThetaOver2 = @sqrt((relQ.v.x * relQ.v.x + relQ.v.y * relQ.v.y) / (relQ.v.z * relQ.v.z + relQ.s * relQ.s));

        // todo verify this Jacobian using a finite difference, unit test?
        const swingAxis = c.b3Normalize(c.b3Cross(coneAxis, twistAxis));
        const perpAxis = c.b3Cross(swingAxis, coneAxis);
        const twistJacobian = c.b3MulAdd(coneAxis, tanThetaOver2, perpAxis);
        const k = c.b3Dot(twistJacobian, c.b3MulMV(invInertiaSum, twistJacobian));
        joint.twistMass = if (k > 0.0) 1.0 / k else 0.0;
        joint.twistJacobian = twistJacobian;
    }

    if (sim.fixedRotation == false) {
        joint.rotationMass = c.b3InvertMatrix(invInertiaSum);
    } else {
        joint.rotationMass = c.b3Mat3_zero;
    }

    joint.springSoftness = c.b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);

    if (context.enableWarmStarting == false) {
        joint.linearImpulse = c.b3Vec3_zero;
        joint.motorImpulse = c.b3Vec3_zero;
        joint.springImpulse = c.b3Vec3_zero;
        joint.swingImpulse = 0.0;
        joint.lowerTwistImpulse = 0.0;
        joint.upperTwistImpulse = 0.0;
    } else if (sim.fixedRotation) {
        joint.motorImpulse = c.b3Vec3_zero;
        joint.springImpulse = c.b3Vec3_zero;
        joint.swingImpulse = 0.0;
        joint.lowerTwistImpulse = 0.0;
        joint.upperTwistImpulse = 0.0;
    }
}

pub export fn b3WarmStartSphericalJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_sphericalJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.sphericalJoint;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    var angularImpulse = c.b3Add(joint.springImpulse, joint.motorImpulse);
    angularImpulse = c.b3MulSub(angularImpulse, joint.swingImpulse, joint.swingAxis);
    angularImpulse = c.b3MulAdd(angularImpulse, joint.lowerTwistImpulse - joint.upperTwistImpulse, joint.twistJacobian);

    vA = c.b3MulSub(vA, mA, joint.linearImpulse);
    wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Add(c.b3Cross(rA, joint.linearImpulse), angularImpulse)));

    vB = c.b3MulAdd(vB, mB, joint.linearImpulse);
    wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Add(c.b3Cross(rB, joint.linearImpulse), angularImpulse)));

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3SolveSphericalJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.sphericalJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const fixedRotation = sim.fixedRotation;
    const quatA = c.b3MulQuat(stateA.deltaRotation, joint.frameA.q);
    const quatB = c.b3MulQuat(stateB.deltaRotation, joint.frameB.q);

    const relQ = c.b3InvMulQuat(quatA, quatB);

    if (fixedRotation == false and
        (joint.enableSpring or joint.enableMotor or joint.enableTwistLimit or joint.enableConeLimit))
    {
        const invInertiaSum = c.b3AddMM(iA, iB);
        var cdot = c.b3Sub(wB, wA);
        var angularImpulse = c.b3Vec3_zero;

        // Solve spring
        if (joint.enableSpring) {
            // Rotation constraint error
            const deltaRotation = c.b3DeltaQuatToRotation(relQ, joint.targetRotation);
            const C = c.b3Neg(c.b3RotateVector(quatA, deltaRotation));

            const bias = c.b3MulSV(joint.springSoftness.biasRate, C);
            const massScale = joint.springSoftness.massScale;
            const impulseScale = joint.springSoftness.impulseScale;

            const impulse = c.b3MulSub(c.b3MulSV(-massScale, c.b3MulMV(joint.rotationMass, c.b3Add(cdot, bias))), impulseScale, joint.springImpulse);
            joint.springImpulse = c.b3Add(joint.springImpulse, impulse);

            cdot = c.b3Add(cdot, c.b3MulMV(invInertiaSum, impulse));
            angularImpulse = c.b3Add(angularImpulse, impulse);
        }

        if (joint.enableMotor) {
            // Motor velocity in joint frame A.
            const motorVelocity = c.b3RotateVector(quatA, joint.motorVelocity);
            var lambda = c.b3Neg(c.b3MulMV(joint.rotationMass, c.b3Sub(cdot, motorVelocity)));
            var newImpulse = c.b3Add(joint.motorImpulse, lambda);
            const length = c.b3Length(newImpulse);
            const maxImpulse = joint.maxMotorTorque * context.h;
            if (length > maxImpulse) {
                newImpulse = c.b3MulSV(maxImpulse / length, newImpulse);
            }

            lambda = c.b3Sub(newImpulse, joint.motorImpulse);
            joint.motorImpulse = newImpulse;

            cdot = c.b3Add(cdot, c.b3MulMV(invInertiaSum, lambda));
            angularImpulse = c.b3Add(angularImpulse, lambda);
        }

        if (joint.enableTwistLimit) {
            const twistAngle = util.twistAngle(relQ);

            // todo does an updated twist axis help?

            const twistJacobian = joint.twistJacobian;
            const twistResponse = c.b3MulMV(invInertiaSum, twistJacobian);

            // Lower limit
            {
                const C = twistAngle - joint.lowerTwistAngle;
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

                const twistCdot = c.b3Dot(cdot, twistJacobian);
                const oldImpulse = joint.lowerTwistImpulse;
                const deltaImpulse = c.b3MaxFloat(-massScale * joint.twistMass * (twistCdot + bias) - impulseScale * oldImpulse, -oldImpulse);
                joint.lowerTwistImpulse = oldImpulse + deltaImpulse;

                cdot = c.b3MulAdd(cdot, deltaImpulse, twistResponse);
                angularImpulse = c.b3MulAdd(angularImpulse, deltaImpulse, twistJacobian);
            }

            // Upper limit
            {
                const C = joint.upperTwistAngle - twistAngle;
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
                const twistCdot = -c.b3Dot(cdot, twistJacobian);
                const oldImpulse = joint.upperTwistImpulse;
                const deltaImpulse = c.b3MaxFloat(-massScale * joint.twistMass * (twistCdot + bias) - impulseScale * oldImpulse, -oldImpulse);
                joint.upperTwistImpulse = oldImpulse + deltaImpulse;

                // sign flipped on applied impulse
                cdot = c.b3MulSub(cdot, deltaImpulse, twistResponse);
                angularImpulse = c.b3MulSub(angularImpulse, deltaImpulse, twistJacobian);
            }
        }

        if (joint.enableConeLimit) {
            const swingAngle = util.swingAngle(relQ);

            // todo does an updated swing axis help?
            // b3Vec3 axisA = b3RotateVector( quatA, b3Vec3_axisZ );
            // b3Vec3 axisB = b3RotateVector( quatB, b3Vec3_axisZ );
            // b3Vec3 swingAxis = b3Normalize( b3Cross( axisA, axisB ) );
            // joint->swingAxis = swingAxis;

            const swingAxis = joint.swingAxis;

            const C = joint.coneAngle - swingAngle;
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
            const swingCdot = -c.b3Dot(cdot, swingAxis);
            const oldImpulse = joint.swingImpulse;
            const deltaImpulse = c.b3MaxFloat(-massScale * joint.swingMass * (swingCdot + bias) - impulseScale * oldImpulse, -oldImpulse);
            joint.swingImpulse = oldImpulse + deltaImpulse;

            // sign flipped on applied impulse
            angularImpulse = c.b3MulSub(angularImpulse, deltaImpulse, swingAxis);
        }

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

            var separation = c.b3Add(c.b3Sub(dcB, dcA), c.b3Sub(rB, rA));
            separation = c.b3Add(separation, joint.deltaCenter);

            bias = c.b3MulSV(sim.constraintSoftness.biasRate, separation);
            massScale = sim.constraintSoftness.massScale;
            impulseScale = sim.constraintSoftness.impulseScale;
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

pub export fn b3DrawSphericalJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    const frameA = c.b3MulWorldTransforms(transformA, sim.localFrameA);

    const length1 = 0.1 * scale;
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length1, c.b3RotateVector(frameA.q, c.b3Vec3_axisX))), c.b3_colorRed, draw.context);
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length1, c.b3RotateVector(frameA.q, c.b3Vec3_axisY))), c.b3_colorGreen, draw.context);
    draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length1, c.b3RotateVector(frameA.q, c.b3Vec3_axisZ))), c.b3_colorBlue, draw.context);

    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);

    const length2 = 0.2 * scale;
    draw.DrawSegmentFcn.?(frameB.p, c.b3OffsetPos(frameB.p, c.b3MulSV(length2, c.b3RotateVector(frameB.q, c.b3Vec3_axisZ))), c.b3_colorOrange, draw.context);

    const joint = &sim.unnamed_0.sphericalJoint;
    const sliceCount = 16;

    // Twist limit
    if (joint.enableTwistLimit) {
        const quatA = frameA.q;
        var quatB = frameB.q;

        if (c.b3DotQuat(quatA, quatB) < 0.0) {
            // this keeps the twist angle in the range [-pi, pi]
            quatB = c.b3NegateQuat(quatB);
        }

        const relQ = c.b3InvMulQuat(quatA, quatB);

        const wedgeRadius = 0.1 * scale;
        for (0..sliceCount) |index| {
            const t1 = @as(f32, @floatFromInt(index + 0)) / @as(f32, sliceCount);
            const alpha1 = (1.0 - t1) * joint.lowerTwistAngle + t1 * joint.upperTwistAngle;
            const t2 = @as(f32, @floatFromInt(index + 1)) / @as(f32, sliceCount);
            const alpha2 = (1.0 - t2) * joint.lowerTwistAngle + t2 * joint.upperTwistAngle;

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

    // Swing limit
    if (joint.enableConeLimit) {
        const radius = 0.1 * scale;
        const coneRadius = radius * c.b3Sin(joint.coneAngle);
        const coneHeight = radius * c.b3Cos(joint.coneAngle);

        for (0..sliceCount) |index| {
            // C: 2.0f * ( index + 0 ) / kSliceCount * B3_PI, int operands promoted to float left to right
            const phi1 = 2.0 * @as(f32, @floatFromInt(index + 0)) / @as(f32, sliceCount) * c.B3_PI;
            const phi2 = 2.0 * @as(f32, @floatFromInt(index + 1)) / @as(f32, sliceCount) * c.B3_PI;

            const vertex1 = c.b3Vec3{ .x = coneRadius * c.b3Cos(phi1), .y = coneRadius * c.b3Sin(phi1), .z = coneHeight };
            const vertex2 = c.b3Vec3{ .x = coneRadius * c.b3Cos(phi2), .y = coneRadius * c.b3Sin(phi2), .z = coneHeight };

            draw.DrawSegmentFcn.?(frameA.p, c.b3TransformWorldPoint(frameA, vertex1), c.b3_colorCyan, draw.context);
            draw.DrawSegmentFcn.?(c.b3TransformWorldPoint(frameA, vertex1), c.b3TransformWorldPoint(frameA, vertex2), c.b3_colorCyan, draw.context);
        }
    }
}
