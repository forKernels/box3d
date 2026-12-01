//! Port of src/distance_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3DistanceJoint_SetLength(jointId: c.b3JointId, length: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(length), "b3IsValidFloat( length )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointSetLength", .{ jointId, length });
    const joint = &util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint;

    joint.length = c.b3ClampFloat(length, util.linearSlop(), util.huge());
    joint.impulse = 0.0;
    joint.lowerImpulse = 0.0;
    joint.upperImpulse = 0.0;
}

pub export fn b3DistanceJoint_GetLength(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.length;
}

pub export fn b3DistanceJoint_EnableLimit(jointId: c.b3JointId, enableLimit: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointEnableLimit", .{ jointId, enableLimit });
    util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.enableLimit = enableLimit;
}

pub export fn b3DistanceJoint_IsLimitEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.enableLimit;
}

pub export fn b3DistanceJoint_SetLengthRange(jointId: c.b3JointId, minLength: f32, maxLength: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(minLength), "b3IsValidFloat( minLength )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(maxLength), "b3IsValidFloat( maxLength )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointSetLengthRange", .{ jointId, minLength, maxLength });
    const joint = &util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint;

    const minClamped = c.b3ClampFloat(minLength, util.linearSlop(), util.huge());
    const maxClamped = c.b3ClampFloat(maxLength, util.linearSlop(), util.huge());
    joint.minLength = c.b3MinFloat(minClamped, maxClamped);
    joint.maxLength = c.b3MaxFloat(minClamped, maxClamped);
    joint.impulse = 0.0;
    joint.lowerImpulse = 0.0;
    joint.upperImpulse = 0.0;
}

pub export fn b3DistanceJoint_GetMinLength(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.minLength;
}

pub export fn b3DistanceJoint_GetMaxLength(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.maxLength;
}

pub export fn b3DistanceJoint_GetCurrentLength(jointId: c.b3JointId) f32 {
    const sim = util.sim(jointId, c.b3_distanceJoint);

    const world: *c.b3World = @as(?*c.b3World, c.b3GetUnlockedWorld(jointId.world0)) orelse return 0.0;

    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformB = c.b3GetBodyTransform(world, sim.bodyIdB);

    const pA = c.b3TransformWorldPoint(transformA, sim.localFrameA.p);
    const pB = c.b3TransformWorldPoint(transformB, sim.localFrameB.p);
    const d = c.b3SubPos(pB, pA);
    return c.b3Length(d);
}

pub export fn b3DistanceJoint_EnableSpring(jointId: c.b3JointId, enableSpring: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointEnableSpring", .{ jointId, enableSpring });
    util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.enableSpring = enableSpring;
}

pub export fn b3DistanceJoint_IsSpringEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.enableSpring;
}

pub export fn b3DistanceJoint_SetSpringForceRange(jointId: c.b3JointId, lowerForce: f32, upperForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(lowerForce), "b3IsValidFloat( lowerForce )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(upperForce), "b3IsValidFloat( upperForce )", @src().fn_name)) return;
    if (!util.checkInput(lowerForce <= upperForce, "lowerForce <= upperForce", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointSetSpringForceRange", .{ jointId, lowerForce, upperForce });
    const joint = &util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint;
    joint.lowerSpringForce = lowerForce;
    joint.upperSpringForce = upperForce;
}

pub export fn b3DistanceJoint_GetSpringForceRange(jointId: c.b3JointId, lowerForce: *f32, upperForce: *f32) void {
    const joint = &util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint;
    lowerForce.* = joint.lowerSpringForce;
    upperForce.* = joint.upperSpringForce;
}

pub export fn b3DistanceJoint_SetSpringHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz), "b3IsValidFloat( hertz )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointSetSpringHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.hertz = hertz;
}

pub export fn b3DistanceJoint_SetSpringDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio), "b3IsValidFloat( dampingRatio )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointSetSpringDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.dampingRatio = dampingRatio;
}

pub export fn b3DistanceJoint_GetSpringHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.hertz;
}

pub export fn b3DistanceJoint_GetSpringDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.dampingRatio;
}

pub export fn b3DistanceJoint_EnableMotor(jointId: c.b3JointId, enableMotor: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointEnableMotor", .{ jointId, enableMotor });
    const joint = &util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint;
    if (enableMotor != joint.enableMotor) {
        joint.enableMotor = enableMotor;
        joint.motorImpulse = 0.0;
    }
}

pub export fn b3DistanceJoint_IsMotorEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.enableMotor;
}

pub export fn b3DistanceJoint_SetMotorSpeed(jointId: c.b3JointId, motorSpeed: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(motorSpeed), "b3IsValidFloat( motorSpeed )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointSetMotorSpeed", .{ jointId, motorSpeed });
    util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.motorSpeed = motorSpeed;
}

pub export fn b3DistanceJoint_GetMotorSpeed(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.motorSpeed;
}

pub export fn b3DistanceJoint_GetMotorForce(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return world.inv_h * util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.motorImpulse;
}

pub export fn b3DistanceJoint_SetMaxMotorForce(jointId: c.b3JointId, force: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(force), "b3IsValidFloat( force )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "DistanceJointSetMaxMotorForce", .{ jointId, force });
    util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.maxMotorForce = force;
}

pub export fn b3DistanceJoint_GetMaxMotorForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_distanceJoint).unnamed_0.distanceJoint.maxMotorForce;
}

pub export fn b3GetDistanceJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const joint = &sim.unnamed_0.distanceJoint;

    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformB = c.b3GetBodyTransform(world, sim.bodyIdB);

    const pA = c.b3TransformWorldPoint(transformA, sim.localFrameA.p);
    const pB = c.b3TransformWorldPoint(transformB, sim.localFrameB.p);
    const d = c.b3SubPos(pB, pA);
    const axis = c.b3Normalize(d);
    const force = (joint.impulse + joint.lowerImpulse - joint.upperImpulse + joint.motorImpulse) * world.inv_h;
    return c.b3MulSV(force, axis);
}

// 1-D constrained system
// m (v2 - v1) = lambda
// v2 + (beta/h) * x1 + gamma * lambda = 0, gamma has units of inverse mass.
// x2 = x1 + h * v2

// 1-D mass-damper-spring system
// m (v2 - v1) + h * d * v2 + h * k *

// C = norm(p2 - p1) - L
// u = (p2 - p1) / norm(p2 - p1)
// Cdot = dot(u, v2 + cross(w2, r2) - v1 - cross(w1, r1))
// J = [-u -cross(r1, u) u cross(r2, u)]
// K = J * invM * JT
//   = invMass1 + invI1 * cross(r1, u)^2 + invMass2 + invI2 * cross(r2, u)^2

pub export fn b3PrepareDistanceJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_distanceJoint);

    // chase body id to the solver set where the body lives
    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    const mA = bodySimA.invMass;
    const iA = bodySimA.invInertiaWorld;
    const mB = bodySimB.invMass;
    const iB = bodySimB.invInertiaWorld;

    sim.invMassA = mA;
    sim.invMassB = mB;
    sim.invIA = iA;
    sim.invIB = iB;

    const joint = &sim.unnamed_0.distanceJoint;

    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // initial anchors in world space
    joint.anchorA = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.anchorB = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));
    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);

    const rA = joint.anchorA;
    const rB = joint.anchorB;
    const separation = c.b3Add(c.b3Sub(rB, rA), joint.deltaCenter);
    const axis = c.b3Normalize(separation);

    // compute effective mass
    const crA = c.b3Cross(rA, axis);
    const crB = c.b3Cross(rB, axis);
    const k = mA + mB + c.b3Dot(crA, c.b3MulMV(iA, crA)) + c.b3Dot(crB, c.b3MulMV(iB, crB));
    joint.axialMass = if (k > 0.0) 1.0 / k else 0.0;

    joint.distanceSoftness = c.b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);

    if (context.enableWarmStarting == false) {
        joint.impulse = 0.0;
        joint.lowerImpulse = 0.0;
        joint.upperImpulse = 0.0;
        joint.motorImpulse = 0.0;
    } else {
        // Clear impulses when features are disabled.
        const soft = joint.enableSpring and (joint.minLength < joint.maxLength or joint.enableLimit == false);

        if (soft and (joint.hertz > 0.0) == false) {
            joint.impulse = 0.0;
        }

        if (soft == false or joint.enableLimit == false) {
            joint.lowerImpulse = 0.0;
            joint.upperImpulse = 0.0;
        }

        if (soft == false or joint.enableMotor == false) {
            joint.motorImpulse = 0.0;
        }
    }
}

pub export fn b3WarmStartDistanceJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_distanceJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.distanceJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.anchorA);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.anchorB);

    const ds = c.b3Add(c.b3Sub(stateB.deltaPosition, stateA.deltaPosition), c.b3Sub(rB, rA));
    const separation = c.b3Add(joint.deltaCenter, ds);
    const axis = c.b3Normalize(separation);

    const axialImpulse = joint.impulse + joint.lowerImpulse - joint.upperImpulse + joint.motorImpulse;
    const P = c.b3MulSV(axialImpulse, axis);

    util.storeVelocity(stateA, c.b3MulSub(stateA.linearVelocity, mA, P), c.b3Sub(stateA.angularVelocity, c.b3MulMV(iA, c.b3Cross(rA, P))));
    util.storeVelocity(stateB, c.b3MulAdd(stateB.linearVelocity, mB, P), c.b3Add(stateB.angularVelocity, c.b3MulMV(iB, c.b3Cross(rB, P))));
}

pub export fn b3SolveDistanceJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    base.assert(sim.type == c.b3_distanceJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.distanceJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    // current anchors
    const rA = c.b3RotateVector(stateA.deltaRotation, joint.anchorA);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.anchorB);

    // current separation
    const ds = c.b3Add(c.b3Sub(stateB.deltaPosition, stateA.deltaPosition), c.b3Sub(rB, rA));
    const separation = c.b3Add(joint.deltaCenter, ds);

    const length = c.b3Length(separation);
    const axis = c.b3Normalize(separation);

    // joint is soft if
    // - spring is enabled
    // - and (joint limit is disabled or limits are not equal)
    if (joint.enableSpring and (joint.minLength < joint.maxLength or joint.enableLimit == false)) {
        // spring
        if (joint.hertz > 0.0) {
            // Cdot = dot(u, v + cross(w, r))
            const vr = c.b3Add(c.b3Sub(vB, vA), c.b3Sub(c.b3Cross(wB, rB), c.b3Cross(wA, rA)));
            const Cdot = c.b3Dot(axis, vr);
            const C = length - joint.length;
            const bias = joint.distanceSoftness.biasRate * C;

            const m = joint.distanceSoftness.massScale * joint.axialMass;
            const oldImpulse = joint.impulse;
            var impulse = -m * (Cdot + bias) - joint.distanceSoftness.impulseScale * oldImpulse;
            const h = context.h;
            joint.impulse = c.b3ClampFloat(joint.impulse + impulse, joint.lowerSpringForce * h, joint.upperSpringForce * h);
            impulse = joint.impulse - oldImpulse;

            const P = c.b3MulSV(impulse, axis);
            vA = c.b3MulSub(vA, mA, P);
            wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));
            vB = c.b3MulAdd(vB, mB, P);
            wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
        }

        if (joint.enableLimit) {
            // lower limit
            {
                const vr = c.b3Add(c.b3Sub(vB, vA), c.b3Sub(c.b3Cross(wB, rB), c.b3Cross(wA, rA)));
                const Cdot = c.b3Dot(axis, vr);

                const C = length - joint.minLength;

                var bias: f32 = 0.0;
                var massCoeff: f32 = 1.0;
                var impulseCoeff: f32 = 0.0;
                if (C > 0.0) {
                    // speculative
                    bias = C * context.inv_h;
                } else if (useBias) {
                    bias = sim.constraintSoftness.biasRate * C;
                    massCoeff = sim.constraintSoftness.massScale;
                    impulseCoeff = sim.constraintSoftness.impulseScale;
                }

                var impulse = -massCoeff * joint.axialMass * (Cdot + bias) - impulseCoeff * joint.lowerImpulse;
                const newImpulse = c.b3MaxFloat(0.0, joint.lowerImpulse + impulse);
                impulse = newImpulse - joint.lowerImpulse;
                joint.lowerImpulse = newImpulse;

                const P = c.b3MulSV(impulse, axis);
                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));
                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
            }

            // upper
            {
                const vr = c.b3Add(c.b3Sub(vA, vB), c.b3Sub(c.b3Cross(wA, rA), c.b3Cross(wB, rB)));
                const Cdot = c.b3Dot(axis, vr);

                const C = joint.maxLength - length;

                var bias: f32 = 0.0;
                var massScale: f32 = 1.0;
                var impulseScale: f32 = 0.0;
                if (C > 0.0) {
                    // speculative
                    bias = C * context.inv_h;
                } else if (useBias) {
                    bias = sim.constraintSoftness.biasRate * C;
                    massScale = sim.constraintSoftness.massScale;
                    impulseScale = sim.constraintSoftness.impulseScale;
                }

                var impulse = -massScale * joint.axialMass * (Cdot + bias) - impulseScale * joint.upperImpulse;
                const newImpulse = c.b3MaxFloat(0.0, joint.upperImpulse + impulse);
                impulse = newImpulse - joint.upperImpulse;
                joint.upperImpulse = newImpulse;

                const P = c.b3MulSV(-impulse, axis);
                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));
                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
            }
        }

        if (joint.enableMotor) {
            const vr = c.b3Add(c.b3Sub(vB, vA), c.b3Sub(c.b3Cross(wB, rB), c.b3Cross(wA, rA)));
            const Cdot = c.b3Dot(axis, vr);
            var impulse = joint.axialMass * (joint.motorSpeed - Cdot);
            const oldImpulse = joint.motorImpulse;
            const maxImpulse = context.h * joint.maxMotorForce;
            joint.motorImpulse = c.b3ClampFloat(joint.motorImpulse + impulse, -maxImpulse, maxImpulse);
            impulse = joint.motorImpulse - oldImpulse;

            const P = c.b3MulSV(impulse, axis);
            vA = c.b3MulSub(vA, mA, P);
            wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));
            vB = c.b3MulAdd(vB, mB, P);
            wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
        }
    } else {
        // rigid constraint
        const vr = c.b3Add(c.b3Sub(vB, vA), c.b3Sub(c.b3Cross(wB, rB), c.b3Cross(wA, rA)));
        const Cdot = c.b3Dot(axis, vr);

        const C = length - joint.length;

        var bias: f32 = 0.0;
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;
        if (useBias) {
            bias = sim.constraintSoftness.biasRate * C;
            massScale = sim.constraintSoftness.massScale;
            impulseScale = sim.constraintSoftness.impulseScale;
        }

        const impulse = -massScale * joint.axialMass * (Cdot + bias) - impulseScale * joint.impulse;
        joint.impulse += impulse;

        const P = c.b3MulSV(impulse, axis);
        vA = c.b3MulSub(vA, mA, P);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));
        vB = c.b3MulAdd(vB, mB, P);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
    }

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3DrawDistanceJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform) void {
    base.assert(sim.type == c.b3_distanceJoint);

    const joint = &sim.unnamed_0.distanceJoint;

    const pA = c.b3TransformWorldPoint(transformA, sim.localFrameA.p);
    const pB = c.b3TransformWorldPoint(transformB, sim.localFrameB.p);

    const axis = c.b3Normalize(c.b3SubPos(pB, pA));

    if (joint.minLength < joint.maxLength and joint.enableLimit) {
        const pMin = c.b3OffsetPos(pA, c.b3MulSV(joint.minLength, axis));
        const pMax = c.b3OffsetPos(pA, c.b3MulSV(joint.maxLength, axis));

        if (joint.minLength > util.linearSlop()) {
            draw.DrawPointFcn.?(pMin, 6.0, c.b3_colorLightGreen, draw.context);
        }

        if (joint.maxLength < util.huge()) {
            draw.DrawPointFcn.?(pMax, 6.0, c.b3_colorRed, draw.context);
        }

        if (joint.minLength > util.linearSlop() and joint.maxLength < util.huge()) {
            draw.DrawSegmentFcn.?(pMin, pMax, c.b3_colorGray, draw.context);
        }
    }

    draw.DrawSegmentFcn.?(pA, pB, c.b3_colorWhite, draw.context);
    draw.DrawPointFcn.?(pA, 4.0, c.b3_colorWhite, draw.context);
    draw.DrawPointFcn.?(pB, 4.0, c.b3_colorWhite, draw.context);

    if (joint.hertz > 0.0 and joint.enableSpring) {
        const pRest = c.b3OffsetPos(pA, c.b3MulSV(joint.length, axis));
        draw.DrawPointFcn.?(pRest, 4.0, c.b3_colorBlue, draw.context);
    }
}
