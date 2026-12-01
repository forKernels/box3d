//! Port of src/tire_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

/// B3_TIRE_MIN_COSINE: clamps the dot product between the suspension axis and the contact normal.
/// Limits the effect of the normal on the suspension compression.
const tire_min_cosine: f32 = 0.25;

pub export fn b3TireJoint_SetContact(jointId: c.b3JointId, localPointA: c.b3Vec3, normal: c.b3Vec3) void {
    if (!util.checkInput(c.b3IsValidVec3(localPointA), "b3IsValidVec3( localPointA )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidVec3(normal) and c.b3IsNormalized(normal), "b3IsValidVec3( normal ) && b3IsNormalized( normal )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_tireJoint);
    const joint = &sim.unnamed_0.tireJoint;

    const rotationA = c.b3GetBodyTransform(world, sim.bodyIdA).q;
    const localNormal = c.b3InvRotateVector(rotationA, normal);

    const p = sim.localFrameA.p;
    const n = joint.localNormal;
    if (p.x == localPointA.x and p.y == localPointA.y and p.z == localPointA.z and n.x == localNormal.x and
        n.y == localNormal.y and n.z == localNormal.z)
    {
        return;
    }

    util.rec(world, "TireJointSetContact", .{ jointId, localPointA, normal });
    sim.localFrameA.p = localPointA;
    joint.localNormal = localNormal;
}

pub export fn b3TireJoint_GetNormal(jointId: c.b3JointId) c.b3Vec3 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_tireJoint);
    const rotationA = c.b3GetBodyTransform(world, sim.bodyIdA).q;
    return c.b3RotateVector(rotationA, sim.unnamed_0.tireJoint.localNormal);
}

pub export fn b3TireJoint_SetBrakeForce(jointId: c.b3JointId, force: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(force) and force >= 0.0, "b3IsValidFloat( force ) && force >= 0.0f", @src().fn_name)) return;

    const sim = util.sim(jointId, c.b3_tireJoint);
    if (sim.unnamed_0.tireJoint.brakeForce == force) {
        return;
    }

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "TireJointSetBrakeForce", .{ jointId, force });
    sim.unnamed_0.tireJoint.brakeForce = force;
}

pub export fn b3TireJoint_GetBrakeForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.brakeForce;
}

/// Distance of contact point to the axle accounting for lean. Equal to the wheel radius
/// when lean is zero.
fn contactRadius(joint: *const c.b3TireJoint, normal: c.b3Vec3, axle: c.b3Vec3) f32 {
    const lean = c.b3Dot(normal, axle);
    const upright = @sqrt(c.b3MaxFloat(0.0, 1.0 - lean * lean));
    return (joint.radius - joint.halfWidth) * upright + joint.halfWidth;
}

fn suspensionLength(sim: *const c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform) f32 {
    const joint = &sim.unnamed_0.tireJoint;
    const pA = c.b3TransformWorldPoint(transformA, sim.localFrameA.p);
    const mount = c.b3TransformWorldPoint(transformB, sim.localFrameB.p);
    const normal = c.b3RotateVector(transformA.q, joint.localNormal);
    const frameQB = c.b3MulQuat(transformB.q, sim.localFrameB.q);
    const axis = c.b3RotateVector(frameQB, c.b3Vec3_axisX);
    const axle = c.b3RotateVector(frameQB, c.b3Vec3_axisZ);
    const cosine = c.b3MaxFloat(c.b3Dot(axis, normal), tire_min_cosine);
    const clearance = c.b3Dot(c.b3SubPos(mount, pA), normal) - contactRadius(joint, normal, axle);
    return clearance / cosine;
}

pub export fn b3TireJoint_GetSuspensionLength(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_tireJoint);
    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformB = c.b3GetBodyTransform(world, sim.bodyIdB);
    return suspensionLength(sim, transformA, transformB);
}

pub export fn b3TireJoint_GetNormalForce(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const joint = &util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint;
    return world.inv_h * (joint.suspensionImpulse + joint.stopImpulse);
}

pub export fn b3TireJoint_GetLateralForce(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return world.inv_h * util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.lateralImpulse;
}

pub export fn b3TireJoint_GetRollingForce(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return world.inv_h * util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.rollingImpulse;
}

pub export fn b3TireJoint_IsSaturated(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.saturated;
}

pub export fn b3TireJoint_GetSuspensionImpulse(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.suspensionImpulse;
}

pub export fn b3TireJoint_GetStopImpulse(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.stopImpulse;
}

pub export fn b3TireJoint_GetLateralImpulse(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.lateralImpulse;
}

pub export fn b3TireJoint_GetRollingImpulse(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_tireJoint).unnamed_0.tireJoint.rollingImpulse;
}

pub export fn b3GetTireJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const joint = &sim.unnamed_0.tireJoint;
    var impulse = c.b3MulSV(joint.suspensionImpulse + joint.stopImpulse, joint.normal);
    impulse = c.b3MulAdd(impulse, joint.lateralImpulse, joint.lateralAxis);
    impulse = c.b3MulAdd(impulse, joint.rollingImpulse, joint.rollingAxis);
    return c.b3MulSV(world.inv_h, impulse);
}

fn axialMass(mA: f32, mB: f32, iA: c.b3Matrix3, iB: c.b3Matrix3, rA: c.b3Vec3, rB: c.b3Vec3, axis: c.b3Vec3) f32 {
    const rnA = c.b3Cross(rA, axis);
    const rnB = c.b3Cross(rB, axis);
    const k = mA + mB + c.b3Dot(rnA, c.b3MulMV(iA, rnA)) + c.b3Dot(rnB, c.b3MulMV(iB, rnB));
    return if (k > 0.0) 1.0 / k else 0.0;
}

pub export fn b3PrepareTireJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_tireJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    const mA = bodySimA.invMass;
    const mB = bodySimB.invMass;
    const iA = bodySimA.invInertiaWorld;
    const iB = bodySimB.invInertiaWorld;

    sim.invMassA = mA;
    sim.invMassB = mB;
    sim.invIA = iA;
    sim.invIB = iB;

    const joint = &sim.unnamed_0.tireJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    const qA = bodySimA.transform.q;
    const qB = bodySimB.transform.q;
    const frameQB = c.b3MulQuat(qB, sim.localFrameB.q);

    joint.originA = c.b3RotateVector(qA, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.mountB = c.b3RotateVector(qB, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));
    joint.axis = c.b3RotateVector(frameQB, c.b3Vec3_axisX);
    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);

    const normal = c.b3RotateVector(qA, joint.localNormal);
    joint.normal = normal;
    joint.cosine = c.b3MaxFloat(c.b3Dot(joint.axis, normal), tire_min_cosine);

    const axle = c.b3RotateVector(frameQB, c.b3Vec3_axisZ);
    joint.contactRadius = contactRadius(joint, normal, axle);

    const separation = c.b3Sub(c.b3Add(joint.deltaCenter, joint.mountB), joint.originA);
    const clearance = c.b3Dot(separation, normal) - joint.contactRadius;
    const length = c.b3ClampFloat(clearance / joint.cosine, 0.0, joint.maxLength);

    const wheelContact = c.b3Sub(c.b3MulSub(joint.mountB, length, joint.axis), c.b3MulSV(joint.contactRadius, normal));
    joint.anchorB = wheelContact;

    const contactFromA = c.b3Add(joint.deltaCenter, wheelContact);
    const height = c.b3Dot(c.b3Sub(contactFromA, joint.originA), normal);
    joint.anchorA = c.b3MulSub(contactFromA, height, normal);
    joint.frictionAnchorB = c.b3MulAdd(wheelContact, joint.forceHeight, normal);

    var lateral = c.b3MulSub(axle, c.b3Dot(axle, normal), normal);
    var lateralLength: f32 = undefined;
    lateral = c.b3GetLengthAndNormalize(&lateralLength, lateral);
    if (lateralLength < 0.1) {
        lateral = c.b3Perp(normal);
    }
    joint.lateralAxis = lateral;
    joint.rollingAxis = c.b3Cross(normal, lateral);

    joint.normalMass = axialMass(mA, mB, iA, iB, joint.anchorA, joint.anchorB, normal);
    joint.lateralMass = axialMass(mA, mB, iA, iB, joint.anchorA, joint.frictionAnchorB, lateral);
    joint.rollingMass = axialMass(mA, mB, iA, iB, joint.anchorA, joint.frictionAnchorB, joint.rollingAxis);

    // Softness for extension, compression, and bottom out.
    joint.springSoftness = c.b3MakeSoft(joint.hertz, joint.dampingRatio, context.h);
    joint.bumpSoftness = c.b3MakeSoft(joint.hertz, joint.bumpDampingRatio, context.h);
    joint.stopSoftness = c.b3MakeSoft(joint.stopHertz, joint.stopDampingRatio, context.h);

    if (context.enableWarmStarting == false) {
        joint.suspensionImpulse = 0.0;
        joint.stopImpulse = 0.0;
        joint.lateralImpulse = 0.0;
        joint.rollingImpulse = 0.0;
    }
}

pub export fn b3WarmStartTireJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_tireJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    const joint = &sim.unnamed_0.tireJoint;

    var dummyState = c.b3_identityBodyState;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    const normalImpulse = c.b3MulSV(joint.suspensionImpulse + joint.stopImpulse, joint.normal);
    var frictionImpulse = c.b3MulSV(joint.lateralImpulse, joint.lateralAxis);
    frictionImpulse = c.b3MulAdd(frictionImpulse, joint.rollingImpulse, joint.rollingAxis);
    const linearImpulse = c.b3Add(normalImpulse, frictionImpulse);

    const angularImpulseA = c.b3Cross(joint.anchorA, linearImpulse);
    const angularImpulseB = c.b3Add(c.b3Cross(joint.anchorB, normalImpulse), c.b3Cross(joint.frictionAnchorB, frictionImpulse));

    util.storeVelocity(stateA, c.b3MulSub(stateA.linearVelocity, mA, linearImpulse), c.b3Sub(stateA.angularVelocity, c.b3MulMV(iA, angularImpulseA)));
    util.storeVelocity(stateB, c.b3MulAdd(stateB.linearVelocity, mB, linearImpulse), c.b3Add(stateB.angularVelocity, c.b3MulMV(iB, angularImpulseB)));
}

pub export fn b3SolveTireJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    base.assert(sim.type == c.b3_tireJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    const joint = &sim.unnamed_0.tireJoint;

    var dummyState = c.b3_identityBodyState;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const normal = joint.normal;
    const anchorA = joint.anchorA;
    const anchorB = joint.anchorB;

    const originA = c.b3RotateVector(stateA.deltaRotation, joint.originA);
    const mountB = c.b3RotateVector(stateB.deltaRotation, joint.mountB);
    const dp = c.b3Sub(stateB.deltaPosition, stateA.deltaPosition);
    const separation = c.b3Add(c.b3Add(dp, joint.deltaCenter), c.b3Sub(mountB, originA));
    const clearance = c.b3Dot(separation, normal) - joint.contactRadius;

    // Suspension
    {
        const oldImpulse = joint.suspensionImpulse;
        var newImpulse: f32 = 0.0;

        // Compute extension for speculative suspension.
        const band = util.linearSlop();
        const extension = clearance - joint.maxLength * joint.cosine;

        // Require a small amount of compression to engage the suspension fully.
        if (joint.hertz > 0.0 and extension <= -band) {
            const C = clearance - joint.restLength * joint.cosine;
            const vn = c.b3Dot(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, anchorB)), c.b3Add(vA, c.b3Cross(wA, anchorA))), normal);

            // Used different softness for compression and extension. Lower damping on compression to smooth the ride.
            const softness = if (vn < 0.0) joint.bumpSoftness else joint.springSoftness;
            const impulse = -softness.massScale * joint.normalMass * (vn + softness.biasRate * C) -
                softness.impulseScale * oldImpulse;
            const maxImpulse = context.h * joint.maxSuspensionForce;
            newImpulse = c.b3ClampFloat(oldImpulse + impulse, 0.0, maxImpulse);
        } else if (joint.hertz > 0.0) {
            // The suspension is extended. Use a speculative spring. Don't apply more force than the preload.
            const omega = 2.0 * c.B3_PI * joint.hertz;
            const preload = joint.normalMass * omega * omega * ((joint.restLength - joint.maxLength) * joint.cosine + band);
            const maxImpulse = context.h * c.b3MinFloat(preload, joint.maxSuspensionForce);

            if (maxImpulse > 0.0) {
                var bias: f32 = 0.0;
                var massScale: f32 = 1.0;
                var impulseScale: f32 = 0.0;

                if (extension > 0.0) {
                    bias = extension * context.inv_h;
                } else if (useBias) {
                    const softness = if (joint.indexA == c.B3_NULL_INDEX) context.staticSoftness else context.contactSoftness;
                    bias = c.b3MaxFloat(softness.massScale * softness.biasRate * extension, -context.world.*.contactSpeed);
                    massScale = softness.massScale;
                    impulseScale = softness.impulseScale;
                }

                const vn = c.b3Dot(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, anchorB)), c.b3Add(vA, c.b3Cross(wA, anchorA))), normal);
                const impulse = -joint.normalMass * (massScale * vn + bias) - impulseScale * oldImpulse;
                newImpulse = c.b3ClampFloat(oldImpulse + impulse, 0.0, maxImpulse);
            }
        }

        joint.suspensionImpulse = newImpulse;
        const impulse = newImpulse - oldImpulse;

        const P = c.b3MulSV(impulse, normal);
        vA = c.b3MulSub(vA, mA, P);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(anchorA, P)));
        vB = c.b3MulAdd(vB, mB, P);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(anchorB, P)));
    }

    // Bottom out
    {
        var bias: f32 = 0.0;
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;

        var active = true;
        if (joint.stopHertz > 0.0) {
            // Bottom out?
            active = clearance <= 0.0;
            bias = joint.stopSoftness.massScale * joint.stopSoftness.biasRate * clearance;
            massScale = joint.stopSoftness.massScale;
            impulseScale = joint.stopSoftness.impulseScale;
        } else if (clearance > 0.0) {
            // Speculative
            bias = clearance * context.inv_h;
        } else if (useBias) {
            const softness = if (joint.indexA == c.B3_NULL_INDEX) context.staticSoftness else context.contactSoftness;
            bias = c.b3MaxFloat(softness.massScale * softness.biasRate * clearance, -context.world.*.contactSpeed);
            massScale = softness.massScale;
            impulseScale = softness.impulseScale;
        }

        const vn = c.b3Dot(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, anchorB)), c.b3Add(vA, c.b3Cross(wA, anchorA))), normal);
        var impulse = -joint.normalMass * (massScale * vn + bias) - impulseScale * joint.stopImpulse;
        const newImpulse = if (active) c.b3MaxFloat(joint.stopImpulse + impulse, 0.0) else 0.0;
        impulse = newImpulse - joint.stopImpulse;
        joint.stopImpulse = newImpulse;

        const P = c.b3MulSV(impulse, normal);
        vA = c.b3MulSub(vA, mA, P);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(anchorA, P)));
        vB = c.b3MulAdd(vB, mB, P);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(anchorB, P)));
    }

    // Friction. Technically shouldn't eval during bias, but testing shows it works better with it and performance
    // doesn't matter much for this joint.
    {
        const frictionAnchorB = joint.frictionAnchorB;
        const lateral = joint.lateralAxis;
        const rolling = joint.rollingAxis;

        const normalImpulse = joint.suspensionImpulse + joint.stopImpulse;

        const dv = c.b3Sub(c.b3Add(vB, c.b3Cross(wB, frictionAnchorB)), c.b3Add(vA, c.b3Cross(wA, anchorA)));
        var lateralImpulse = joint.lateralImpulse - joint.lateralMass * c.b3Dot(dv, lateral);
        var rollingImpulse = joint.rollingImpulse - joint.rollingMass * c.b3Dot(dv, rolling);

        // Braking.
        const maxBrakeImpulse = context.h * joint.brakeForce + joint.rollingResistance * normalImpulse;
        rollingImpulse = c.b3ClampFloat(rollingImpulse, -maxBrakeImpulse, maxBrakeImpulse);

        // Lateral and longitudinal friction. Restricted to an ellipse.
        const maxLateral = joint.lateralFriction * normalImpulse;
        const maxRolling = joint.rollingFriction * normalImpulse;
        var saturated = false;
        if (maxLateral > 0.0 and maxRolling > 0.0) {
            const x = lateralImpulse / maxLateral;
            const y = rollingImpulse / maxRolling;
            const s2 = x * x + y * y;
            if (s2 > 1.0) {
                const s = 1.0 / @sqrt(s2);
                lateralImpulse *= s;
                rollingImpulse *= s;
                saturated = true;
            }
        } else {
            lateralImpulse = c.b3ClampFloat(lateralImpulse, -maxLateral, maxLateral);
            rollingImpulse = c.b3ClampFloat(rollingImpulse, -maxRolling, maxRolling);
        }

        joint.saturated = saturated;

        const deltaLateral = lateralImpulse - joint.lateralImpulse;
        const deltaRolling = rollingImpulse - joint.rollingImpulse;
        joint.lateralImpulse = lateralImpulse;
        joint.rollingImpulse = rollingImpulse;

        const P = c.b3MulAdd(c.b3MulSV(deltaLateral, lateral), deltaRolling, rolling);
        vA = c.b3MulSub(vA, mA, P);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(anchorA, P)));
        vB = c.b3MulAdd(vB, mB, P);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(frictionAnchorB, P)));
    }

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3DrawTireJoint(draw: *c.b3DebugDraw, world: *c.b3World, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    base.assert(sim.type == c.b3_tireJoint);
    _ = scale;

    const joint = &sim.unnamed_0.tireJoint;

    const frameQB = c.b3MulQuat(transformB.q, sim.localFrameB.q);
    const axis = c.b3RotateVector(frameQB, c.b3Vec3_axisX);
    const axle = c.b3RotateVector(frameQB, c.b3Vec3_axisZ);
    const normal = c.b3RotateVector(transformA.q, joint.localNormal);
    const pA = c.b3TransformWorldPoint(transformA, sim.localFrameA.p);
    const mount = c.b3TransformWorldPoint(transformB, sim.localFrameB.p);

    const length = suspensionLength(sim, transformA, transformB);
    const drawLength = c.b3ClampFloat(length, 0.0, joint.maxLength);
    const hub = c.b3OffsetPos(mount, c.b3MulSV(-drawLength, axis));

    const normalForce = world.inv_h * (joint.suspensionImpulse + joint.stopImpulse);

    const color: c.b3HexColor = if (normalForce == 0.0)
        c.b3_colorGray
    else if (joint.saturated)
        c.b3_colorRed
    else if (joint.stopImpulse > 0.0)
        c.b3_colorOrange
    else
        c.b3_colorLimeGreen;

    draw.DrawSegmentFcn.?(mount, hub, c.b3_colorWhite, draw.context);
    draw.DrawPointFcn.?(mount, 5.0, c.b3_colorWhite, draw.context);

    var u = c.b3Cross(axle, axis);
    var ul: f32 = undefined;
    u = c.b3GetLengthAndNormalize(&ul, u);
    const v = c.b3Cross(axle, u);

    const segmentCount: c_int = 16;
    const radius = joint.radius;
    var p1 = c.b3OffsetPos(hub, c.b3MulSV(radius, u));
    var i: c_int = 1;
    while (i <= segmentCount) : (i += 1) {
        const angle = 2.0 * c.B3_PI * @as(f32, @floatFromInt(i)) / @as(f32, @floatFromInt(segmentCount));
        const cs = c.b3ComputeCosSin(angle);
        const offset = c.b3MulAdd(c.b3MulSV(radius * cs.cosine, u), radius * cs.sine, v);
        const p2 = c.b3OffsetPos(hub, offset);
        draw.DrawSegmentFcn.?(p1, p2, color, draw.context);
        p1 = p2;
    }

    draw.DrawPointFcn.?(pA, 6.0, color, draw.context);
    draw.DrawSegmentFcn.?(pA, c.b3OffsetPos(pA, c.b3MulSV(0.25 * radius, normal)), c.b3_colorOrange, draw.context);

    if (draw.drawJointExtras) {
        var buffer: [128]u8 = undefined;
        _ = c.snprintf(&buffer, 128, "L = %.3f, N = %.0f, lat = %.0f, roll = %.0f", @as(f64, length), @as(f64, normalForce), @as(f64, world.inv_h * joint.lateralImpulse), @as(f64, world.inv_h * joint.rollingImpulse));
        draw.DrawStringFcn.?(hub, &buffer, color, draw.context);
    }
}
