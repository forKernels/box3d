//! Port of src/mover_joint.c.
const base = @import("base.zig");
const array = @import("array.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3MoverJoint_SetLinearVelocity(jointId: c.b3JointId, velocity: c.b3Vec3) void {
    if (!util.checkInput(c.b3IsValidVec3(velocity), "b3IsValidVec3( velocity )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MoverJointSetLinearVelocity", .{ jointId, velocity });
    util.sim(jointId, c.b3_moverJoint).unnamed_0.moverJoint.linearVelocity = velocity;
}

pub export fn b3MoverJoint_GetLinearVelocity(jointId: c.b3JointId) c.b3Vec3 {
    return util.sim(jointId, c.b3_moverJoint).unnamed_0.moverJoint.linearVelocity;
}

pub export fn b3MoverJoint_SetMaxVelocityForce(jointId: c.b3JointId, maxForce: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxForce) and maxForce >= 0.0, "b3IsValidFloat( maxForce ) && maxForce >= 0.0f", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MoverJointSetMaxVelocityForce", .{ jointId, maxForce });
    util.sim(jointId, c.b3_moverJoint).unnamed_0.moverJoint.maxForce = maxForce;
}

pub export fn b3MoverJoint_GetMaxVelocityForce(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_moverJoint).unnamed_0.moverJoint.maxForce;
}

pub export fn b3GetMoverJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const joint = &sim.unnamed_0.moverJoint;
    const P = c.b3Blend2(joint.impulse.x, joint.axisX, joint.impulse.y, joint.axisZ);
    return c.b3MulSV(world.inv_h, P);
}

pub export fn b3PrepareMoverJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_moverJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimB = bodies.simB;

    const mA = bodies.simA.invMass;
    const mB = bodySimB.invMass;

    sim.invMassA = mA;
    sim.invMassB = mB;
    sim.invIA = c.b3Mat3_zero;
    sim.invIB = c.b3Mat3_zero;

    const joint = &sim.unnamed_0.moverJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    const quatB = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    const matrixB = c.b3MakeMatrixFromQuat(quatB);
    joint.axisX = matrixB.cx;
    joint.axisZ = matrixB.cz;

    const k = mA + mB;
    joint.linearMass = if (k > 0.0) 1.0 / k else 0.0;

    if (context.enableWarmStarting == false) {
        joint.impulse = .{};
    }
}

pub export fn b3WarmStartMoverJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_moverJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;

    const joint = &sim.unnamed_0.moverJoint;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    const P = c.b3Blend2(joint.impulse.x, joint.axisX, joint.impulse.y, joint.axisZ);
    util.storeLinearVelocity(stateA, c.b3MulSub(stateA.linearVelocity, mA, P));
    util.storeLinearVelocity(stateB, c.b3MulAdd(stateB.linearVelocity, mB, P));
}

pub export fn b3SolveMoverJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_moverJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.moverJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var vB = stateB.linearVelocity;

    const maxForce = joint.maxForce;
    const vr = c.b3Sub(c.b3Sub(vB, vA), joint.linearVelocity);
    const cdot = c.b3Vec2{ .x = c.b3Dot(vr, joint.axisX), .y = c.b3Dot(vr, joint.axisZ) };
    var deltaImpulse = c.b3MulSV2(-joint.linearMass, cdot);
    var newImpulse = c.b3Vec2{
        .x = joint.impulse.x + deltaImpulse.x,
        .y = joint.impulse.y + deltaImpulse.y,
    };

    const maxImpulse = context.h * maxForce;

    const lengthSquared = c.b3Dot2(newImpulse, newImpulse);
    if (lengthSquared > maxImpulse * maxImpulse) {
        const scale = maxImpulse / @sqrt(lengthSquared);
        newImpulse.x *= scale;
        newImpulse.y *= scale;
    }

    deltaImpulse = c.b3Sub2(newImpulse, joint.impulse);
    joint.impulse = newImpulse;

    const P = c.b3Blend2(deltaImpulse.x, joint.axisX, deltaImpulse.y, joint.axisZ);
    vA = c.b3MulSub(vA, mA, P);
    vB = c.b3MulAdd(vB, mB, P);

    util.storeLinearVelocity(stateA, vA);
    util.storeLinearVelocity(stateB, vB);
}

fn lerpColor(a: c.b3HexColor, b: c.b3HexColor, t: f32) c.b3HexColor {
    var result: u32 = 0;
    var shift: u5 = 0;
    while (shift < 24) : (shift += 8) {
        const ca: f32 = @floatFromInt((a >> shift) & 0xFF);
        const cb: f32 = @floatFromInt((b >> shift) & 0xFF);
        const channel: u32 = @intFromFloat(c.b3LerpFloat(ca, cb, t) + 0.5);
        result |= channel << shift;
    }
    return result;
}

fn drawArrow(draw: *c.b3DebugDraw, a: c.b3Pos, b: c.b3Pos, planeNormal: c.b3Vec3, size: f32, color: c.b3HexColor) void {
    draw.DrawSegmentFcn.?(a, b, color, draw.context);

    const shaft = c.b3SubPos(b, a);
    const shaftLen = c.b3Length(shaft);
    if (shaftLen < 1e-6) {
        return;
    }

    const dir = c.b3Vec3{ .x = shaft.x / shaftLen, .y = shaft.y / shaftLen, .z = shaft.z / shaftLen };
    const headLen = size;

    const perp = c.b3Normalize(c.b3Cross(planeNormal, dir));
    const backFromTip = c.b3MulSV(-headLen, dir);
    const sideStep = c.b3MulSV(headLen * 0.5, perp);
    const tip1 = c.b3OffsetPos(b, c.b3Add(backFromTip, sideStep));
    const tip2 = c.b3OffsetPos(b, c.b3Sub(backFromTip, sideStep));
    draw.DrawSegmentFcn.?(b, tip1, color, draw.context);
    draw.DrawSegmentFcn.?(b, tip2, color, draw.context);
}

pub export fn b3DrawMoverJoint(draw: *c.b3DebugDraw, world: *c.b3World, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform) void {
    base.assert(sim.type == c.b3_moverJoint);
    _ = transformA;

    const joint = &sim.unnamed_0.moverJoint;

    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);
    const matrixB = c.b3MakeMatrixFromQuat(frameB.q);
    const axisX = matrixB.cx;
    const axisZ = matrixB.cz;

    const bodyA = array.get(&world.bodies, sim.bodyIdA);
    const bodyB = array.get(&world.bodies, sim.bodyIdB);
    const stateA: ?*c.b3BodyState = c.b3GetBodyState(world, bodyA);
    const stateB: ?*c.b3BodyState = c.b3GetBodyState(world, bodyB);
    const vA = if (stateA) |s| s.linearVelocity else c.b3Vec3_zero;
    const vB = if (stateB) |s| s.linearVelocity else c.b3Vec3_zero;

    const velocityError = c.b3Sub(c.b3Sub(vB, vA), joint.linearVelocity);
    const planarVelocityError = c.b3Vec2{ .x = c.b3Dot(velocityError, axisX), .y = c.b3Dot(velocityError, axisZ) };
    const targetVelocity = c.b3Vec2{ .x = c.b3Dot(joint.linearVelocity, axisX), .y = c.b3Dot(joint.linearVelocity, axisZ) };

    // Colorize ring by ratio of velocity error magnitude to target speed.
    var color: c.b3HexColor = c.b3_colorWhite;
    const targetSpeed = c.b3Length2(targetVelocity);
    if (targetSpeed > 0.0) {
        const t = c.b3ClampFloat(c.b3Length2(planarVelocityError) / targetSpeed, 0.0, 1.0);
        color = lerpColor(c.b3_colorWhite, c.b3_colorBlue, t);
    }

    const radius = draw.jointScale;
    const rx = c.b3MulSV(radius, axisX);
    const rz = c.b3MulSV(radius, axisZ);
    const segmentCount = 32;
    const cs = c.b3ComputeCosSin(2.0 * c.B3_PI / @as(f32, segmentCount));
    var x1: f32 = 1.0;
    var y1: f32 = 0.0;
    var p1 = c.b3OffsetPos(frameB.p, rx);
    for (0..segmentCount) |_| {
        const x2 = cs.cosine * x1 - cs.sine * y1;
        const y2 = cs.sine * x1 + cs.cosine * y1;
        const p2 = c.b3OffsetPos(frameB.p, c.b3Blend2(x2, rx, y2, rz));
        draw.DrawSegmentFcn.?(p1, p2, color, draw.context);
        x1 = x2;
        y1 = y2;
        p1 = p2;
    }

    if (joint.maxForce > 0.0) {
        const force = c.b3Blend2(joint.impulse.x, rx, joint.impulse.y, rz);
        const dir = c.b3Normalize(force);
        const origin = c.b3OffsetPos(frameB.p, c.b3MulSV(-radius, dir));
        const scale = world.inv_h / joint.maxForce;
        const tip = c.b3OffsetPos(origin, c.b3MulSV(scale, force));
        drawArrow(draw, origin, tip, matrixB.cy, 0.1 * draw.jointScale, c.b3_colorWhite);
    }
}
