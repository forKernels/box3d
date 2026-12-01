//! Port of src/pogo_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3PogoJoint_SetRestLength(jointId: c.b3JointId, length: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(length) and length >= 0.0, "b3IsValidFloat( length ) && length >= 0.0f", @src().fn_name)) return;

    const joint = util.sim(jointId, c.b3_pogoJoint);
    if (joint.unnamed_0.pogoJoint.restLength == length) {
        return;
    }

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PogoJointSetRestLength", .{ jointId, length });
    joint.unnamed_0.pogoJoint.restLength = length;
}

pub export fn b3PogoJoint_GetRestLength(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.restLength;
}

pub export fn b3PogoJoint_SetSpringHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz) and hertz >= 0.0, "b3IsValidFloat( hertz ) && hertz >= 0.0f", @src().fn_name)) return;

    const joint = util.sim(jointId, c.b3_pogoJoint);
    if (joint.unnamed_0.pogoJoint.hertz == hertz) {
        return;
    }

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PogoJointSetSpringHertz", .{ jointId, hertz });
    joint.unnamed_0.pogoJoint.hertz = hertz;
}

pub export fn b3PogoJoint_GetSpringHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.hertz;
}

pub export fn b3PogoJoint_SetSpringDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio) and dampingRatio >= 0.0, "b3IsValidFloat( dampingRatio ) && dampingRatio >= 0.0f", @src().fn_name)) return;

    const joint = util.sim(jointId, c.b3_pogoJoint);
    if (joint.unnamed_0.pogoJoint.dampingRatio == dampingRatio) {
        return;
    }

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PogoJointSetSpringDampingRatio", .{ jointId, dampingRatio });
    joint.unnamed_0.pogoJoint.dampingRatio = dampingRatio;
}

pub export fn b3PogoJoint_GetSpringDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.dampingRatio;
}

pub export fn b3PogoJoint_SetMaxTensionForce(jointId: c.b3JointId, force: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(force) and force >= 0.0, "b3IsValidFloat( force ) && force >= 0.0f", @src().fn_name)) return;

    const joint = util.sim(jointId, c.b3_pogoJoint);
    if (joint.unnamed_0.pogoJoint.maxTensionForce == force) {
        return;
    }

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PogoJointSetMaxTensionForce", .{ jointId, force });
    joint.unnamed_0.pogoJoint.maxTensionForce = force;
}

pub export fn b3PogoJoint_GetMaxTensionForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.maxTensionForce;
}

pub export fn b3PogoJoint_SetMaxCompressionForce(jointId: c.b3JointId, force: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(force) and force >= 0.0, "b3IsValidFloat( force ) && force >= 0.0f", @src().fn_name)) return;

    const joint = util.sim(jointId, c.b3_pogoJoint);
    if (joint.unnamed_0.pogoJoint.maxCompressionForce == force) {
        return;
    }

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PogoJointSetMaxCompressionForce", .{ jointId, force });
    joint.unnamed_0.pogoJoint.maxCompressionForce = force;
}

pub export fn b3PogoJoint_GetMaxCompressionForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.maxCompressionForce;
}

pub export fn b3PogoJoint_SetNormal(jointId: c.b3JointId, normal: c.b3Vec3) void {
    if (!util.checkInput(c.b3IsValidVec3(normal) and c.b3IsNormalized(normal), "b3IsValidVec3( normal ) && b3IsNormalized( normal )", @src().fn_name)) return;

    const joint = util.sim(jointId, c.b3_pogoJoint);
    const current = joint.unnamed_0.pogoJoint.normal;
    if (current.x == normal.x and current.y == normal.y and current.z == normal.z) {
        return;
    }

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "PogoJointSetNormal", .{ jointId, normal });
    joint.unnamed_0.pogoJoint.normal = normal;
}

pub export fn b3PogoJoint_GetNormal(jointId: c.b3JointId) c.b3Vec3 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.normal;
}

pub export fn b3PogoJoint_GetCurrentLength(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_pogoJoint);

    const worldTransformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformA = c.b3ToRelativeTransform(worldTransformA, worldTransformA.p);
    const transformB = c.b3ToRelativeTransform(c.b3GetBodyTransform(world, sim.bodyIdB), worldTransformA.p);

    const axis = c.b3RotateVector(c.b3MulQuat(transformB.q, sim.localFrameB.q), c.b3Vec3_axisY);
    const pA = c.b3TransformPoint(transformA, sim.localFrameA.p);
    const pB = c.b3TransformPoint(transformB, sim.localFrameB.p);
    return c.b3Dot(c.b3Sub(pB, pA), axis);
}

pub export fn b3PogoJoint_GetImpulse(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.impulse;
}

pub export fn b3PogoJoint_GetCurrentSpeed(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_pogoJoint).unnamed_0.pogoJoint.velocity;
}

pub export fn b3GetPogoJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    return c.b3MulSV(world.inv_h * sim.unnamed_0.pogoJoint.impulse, sim.unnamed_0.pogoJoint.normal);
}

pub export fn b3PreparePogoJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_pogoJoint);

    // chase body id to the solver set where the body lives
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

    const joint = &sim.unnamed_0.pogoJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    // Compute the initial center delta. Incremental position updates are relative to this.
    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);

    const rnA = c.b3Cross(joint.frameA.p, joint.normal);
    const rnB = c.b3Cross(joint.frameB.p, joint.normal);
    const k = mA + mB + c.b3Dot(rnA, c.b3MulMV(iA, rnA)) + c.b3Dot(rnB, c.b3MulMV(iB, rnB));
    joint.linearMass = if (k > 0.0) 1.0 / k else 0.0;

    if (context.enableWarmStarting == false) {
        joint.velocity = 0.0;
        joint.impulse = 0.0;
    }
}

pub export fn b3WarmStartPogoJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_pogoJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    const joint = &sim.unnamed_0.pogoJoint;

    if (joint.hertz == 0.0) {
        joint.impulse = 0.0;
        return;
    }

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    const linearImpulse = c.b3MulSV(joint.impulse, joint.normal);

    util.storeVelocity(
        stateA,
        c.b3MulSub(stateA.linearVelocity, mA, linearImpulse),
        c.b3Sub(stateA.angularVelocity, c.b3MulMV(iA, c.b3Cross(rA, linearImpulse))),
    );
    util.storeVelocity(
        stateB,
        c.b3MulAdd(stateB.linearVelocity, mB, linearImpulse),
        c.b3Add(stateB.angularVelocity, c.b3MulMV(iB, c.b3Cross(rB, linearImpulse))),
    );
}

pub export fn b3SolvePogoJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    base.assert(sim.type == c.b3_pogoJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.pogoJoint;
    if (joint.hertz == 0.0) {
        joint.impulse = 0.0;
        joint.velocity = 0.0;
        return;
    }

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    var bias: f32 = 0.0;
    if (useBias) {
        // This is a custom pogo position correction designed to avoid feeding velocity into
        // the mover body. Otherwise the mover can make huge jumps going up stairs. This still
        // works with continuous collision.

        const dcA = stateA.deltaPosition;
        const dcB = stateB.deltaPosition;
        const d = c.b3Add(c.b3Add(c.b3Sub(dcB, dcA), c.b3Sub(rB, rA)), joint.deltaCenter);

        // The pogo axis is usually fixed as the world y-axis. Different than the ground normal.
        const pogoAxis = c.b3RotateVector(joint.frameB.q, c.b3Vec3_axisY);
        const C = c.b3Dot(pogoAxis, d) - joint.restLength;

        // This could be divided by dot(joint->normal, pogoAxis) to account for the constraint
        // direction, but I'd rather diminish the pogo recovery rate than risk making it huge.
        joint.velocity = c.b3SpringDamper(joint.hertz, joint.dampingRatio, C, joint.velocity, context.h);
        bias = -joint.velocity;
    }

    const vr = c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), c.b3Add(vA, c.b3Cross(wA, rA)));
    const cdot = c.b3Dot(joint.normal, vr);

    const maxTensionImpulse = context.h * joint.maxTensionForce;
    const maxCompressionImpulse = context.h * joint.maxCompressionForce;
    const oldImpulse = joint.impulse;
    var impulse = -joint.linearMass * (cdot + bias);
    joint.impulse = c.b3ClampFloat(joint.impulse + impulse, -maxTensionImpulse, maxCompressionImpulse);
    impulse = joint.impulse - oldImpulse;

    const P = c.b3MulSV(impulse, joint.normal);
    vA = c.b3MulSub(vA, mA, P);
    wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));
    vB = c.b3MulAdd(vB, mB, P);
    wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3DrawPogoJoint(draw: *c.b3DebugDraw, world: *c.b3World, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    base.assert(sim.type == c.b3_pogoJoint);

    const joint = &sim.unnamed_0.pogoJoint;

    const pA = c.b3TransformWorldPoint(transformA, sim.localFrameA.p);
    const pB = c.b3TransformWorldPoint(transformB, sim.localFrameB.p);
    const axis = c.b3RotateVector(c.b3MulQuat(transformB.q, sim.localFrameB.q), c.b3Vec3_axisY);
    const perp1 = c.b3Perp(axis);
    const perp2 = c.b3Cross(axis, perp1);

    const length = c.b3Dot(c.b3SubPos(pB, pA), axis);
    const foot = c.b3OffsetPos(pB, c.b3MulSV(-length, axis));

    const force = world.inv_h * joint.impulse;

    // Tolerance for reaching max force.
    const saturation: f32 = 0.99;

    const color: c.b3HexColor = if (joint.hertz == 0.0)
        c.b3_colorGray
    else if (force > 0.0 and force >= saturation * joint.maxCompressionForce)
        c.b3_colorRed
    else if (force < 0.0 and -force >= saturation * joint.maxTensionForce)
        c.b3_colorRed
    else if (force > 0.0)
        c.b3_colorLimeGreen
    else if (force < 0.0)
        c.b3_colorDeepSkyBlue
    else
        c.b3_colorLightGray;

    // Spring
    const segmentCount: c_int = 12;
    const width = 0.1 * scale;
    var p1 = pB;
    var i: c_int = 1;
    while (i <= segmentCount) : (i += 1) {
        const side: f32 = if (i == segmentCount) 0.0 else if (i & 1 != 0) width else -width;
        const t = @as(f32, @floatFromInt(i)) / @as(f32, @floatFromInt(segmentCount));
        const p2 = c.b3OffsetPos(pB, c.b3MulAdd(c.b3MulSV(-t * length, axis), side, perp2));
        draw.DrawSegmentFcn.?(p1, p2, color, draw.context);
        p1 = p2;
    }

    // Ground plane
    const rest = c.b3OffsetPos(pB, c.b3MulSV(-joint.restLength, axis));
    const tick = 1.5 * width;
    draw.DrawSegmentFcn.?(c.b3OffsetPos(rest, c.b3MulSV(-tick, perp1)), c.b3OffsetPos(rest, c.b3MulSV(tick, perp1)), c.b3_colorWhite, draw.context);
    draw.DrawSegmentFcn.?(c.b3OffsetPos(rest, c.b3MulSV(-tick, perp2)), c.b3OffsetPos(rest, c.b3MulSV(tick, perp2)), c.b3_colorWhite, draw.context);

    if (c.b3Length(c.b3SubPos(pA, foot)) > util.linearSlop()) {
        draw.DrawSegmentFcn.?(foot, pA, c.b3_colorDimGray, draw.context);
    }

    draw.DrawPointFcn.?(pA, 6.0, color, draw.context);
    draw.DrawSegmentFcn.?(pA, c.b3OffsetPos(pA, c.b3MulSV(0.5 * scale, joint.normal)), c.b3_colorOrange, draw.context);

    if (draw.drawJointExtras) {
        var buffer: [96]u8 = undefined;
        _ = c.snprintf(&buffer, 96, "length = %.3f, rest = %.3f, f = %.1f, v = %.3f", @as(f64, length), @as(f64, joint.restLength), @as(f64, force), @as(f64, joint.velocity));
        draw.DrawStringFcn.?(pB, &buffer, color, draw.context);
    }
}
