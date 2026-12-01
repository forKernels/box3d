//! Port of src/motion_lock_joint.c.
const base = @import("base.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3MotionLockJoint_EnableLinearLock(jointId: c.b3JointId, axis: c_int, flag: bool) void {
    if (!util.checkInput(0 <= axis and axis < 3, "0 <= axis && axis < 3", @src().fn_name)) return;
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotionLockJointEnableLinearLock", .{ jointId, axis, flag });
    const joint = &util.sim(jointId, c.b3_motionLockJoint).unnamed_0.motionLockJoint;
    const i: usize = @intCast(axis);
    if (flag != joint.lockLinear[i]) {
        joint.lockLinear[i] = flag;
        if (axis == 0) {
            joint.linearImpulse.x = 0.0;
        } else if (axis == 1) {
            joint.linearImpulse.y = 0.0;
        } else {
            joint.linearImpulse.z = 0.0;
        }
    }
}

pub export fn b3MotionLockJoint_IsLinearLockEnabled(jointId: c.b3JointId, axis: c_int) bool {
    if (!util.checkInput(0 <= axis and axis < 3, "0 <= axis && axis < 3", @src().fn_name)) return false;
    return util.sim(jointId, c.b3_motionLockJoint).unnamed_0.motionLockJoint.lockLinear[@intCast(axis)];
}

pub export fn b3MotionLockJoint_EnableAngularLock(jointId: c.b3JointId, flag: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "MotionLockJointEnableAngularLock", .{ jointId, flag });
    const joint = &util.sim(jointId, c.b3_motionLockJoint).unnamed_0.motionLockJoint;
    if (flag != joint.lockRotationXY) {
        joint.lockRotationXY = flag;
        joint.angularImpulse = .{ .x = 0.0, .y = 0.0 };
    }
}

pub export fn b3MotionLockJoint_IsAngularLockEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_motionLockJoint).unnamed_0.motionLockJoint.lockRotationXY;
}

pub export fn b3GetMotionLockJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    var force = c.b3MulSV(world.inv_h, sim.unnamed_0.motionLockJoint.linearImpulse);
    force = c.b3RotateVector(sim.localFrameA.q, force);
    return c.b3RotateVector(transformA.q, force);
}

pub export fn b3GetMotionLockJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const joint = &sim.unnamed_0.motionLockJoint;
    const impulse = c.b3Blend2(joint.angularImpulse.x, joint.perpAxisX, joint.angularImpulse.y, joint.perpAxisY);
    return c.b3MulSV(world.inv_h, impulse);
}

fn isZeroInverseInertia(m: c.b3Matrix3) bool {
    return m.cx.x == 0.0 and m.cy.y == 0.0 and m.cz.z == 0.0;
}

const PerpAxes = struct { x: c.b3Vec3, y: c.b3Vec3 };

fn computePerpAxes(quatA: c.b3Quat, relQ: c.b3Quat) PerpAxes {
    const rX = c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisX), c.b3Cross(relQ.v, c.b3Vec3_axisX));
    const rY = c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisY), c.b3Cross(relQ.v, c.b3Vec3_axisY));
    return .{
        .x = c.b3MulSV(0.5, c.b3RotateVector(quatA, rX)),
        .y = c.b3MulSV(0.5, c.b3RotateVector(quatA, rY)),
    };
}

fn separation(joint: *const c.b3MotionLockJoint, stateA: *const c.b3BodyState, stateB: *const c.b3BodyState, rA: c.b3Vec3, rB: c.b3Vec3) c.b3Vec3 {
    const dpA = c.b3Add(stateA.deltaPosition, c.b3Sub(rA, joint.frameA.p));
    const dpB = c.b3Add(stateB.deltaPosition, c.b3Sub(rB, joint.frameB.p));
    return c.b3Add(joint.separation, c.b3Sub(dpB, dpA));
}

pub export fn b3PrepareMotionLockJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_motionLockJoint);

    const bodies = util.prepareBodies(context.world, sim);
    const bodySimA = bodies.simA;
    const bodySimB = bodies.simB;

    sim.invMassA = bodySimA.invMass;
    sim.invMassB = bodySimB.invMass;
    sim.invIA = bodySimA.invInertiaWorld;
    sim.invIB = bodySimB.invInertiaWorld;

    const invInertiaSum = c.b3AddMM(sim.invIA, sim.invIB);
    sim.fixedRotation = c.b3Det(invInertiaSum) < 1000.0 * c.FLT_MIN;

    const joint = &sim.unnamed_0.motionLockJoint;
    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    // In double precision the frameA position can be very large when body A is at the origin. This helps mitigate it.
    // But it is probably better to use a motion lock body that is closer.
    const posA = c.b3OffsetPos(bodySimA.center, joint.frameA.p);
    const posB = c.b3OffsetPos(bodySimB.center, joint.frameB.p);
    joint.separation = c.b3SubPos(posB, posA);

    const zeroIA = isZeroInverseInertia(sim.invIA);
    const zeroIB = isZeroInverseInertia(sim.invIB);
    const anchorAtCenterB = joint.frameB.p.x == 0.0 and joint.frameB.p.y == 0.0 and joint.frameB.p.z == 0.0;
    joint.diagonal = zeroIA and (zeroIB or anchorAtCenterB);

    var quatB = joint.frameB.q;
    if (c.b3DotQuat(joint.frameA.q, quatB) < 0.0) {
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(joint.frameA.q, quatB);
    const perp = computePerpAxes(joint.frameA.q, relQ);
    joint.perpAxisX = perp.x;
    joint.perpAxisY = perp.y;

    if (context.enableWarmStarting == false) {
        joint.linearImpulse = c.b3Vec3_zero;
        joint.angularImpulse = .{ .x = 0.0, .y = 0.0 };
    } else if (sim.fixedRotation) {
        joint.angularImpulse = .{ .x = 0.0, .y = 0.0 };
    }
}

pub export fn b3WarmStartMotionLockJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_motionLockJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.motionLockJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);
    const d = separation(joint, stateA, stateB, rA, rB);

    const axes = c.b3MakeMatrixFromQuat(c.b3MulQuat(stateA.deltaRotation, joint.frameA.q));
    const lambda = joint.linearImpulse;
    const P = c.b3Blend3(lambda.x, axes.cx, lambda.y, axes.cy, lambda.z, axes.cz);

    const angularImpulse = c.b3Blend2(joint.angularImpulse.x, joint.perpAxisX, joint.angularImpulse.y, joint.perpAxisY);
    const LA = c.b3Add(c.b3Cross(c.b3Add(rA, d), P), angularImpulse);
    const LB = c.b3Add(c.b3Cross(rB, P), angularImpulse);

    util.storeVelocity(stateA, c.b3MulSub(stateA.linearVelocity, mA, P), c.b3Sub(stateA.angularVelocity, c.b3MulMV(iA, LA)));
    util.storeVelocity(stateB, c.b3MulAdd(stateB.linearVelocity, mB, P), c.b3Add(stateB.angularVelocity, c.b3MulMV(iB, LB)));
}

pub export fn b3SolveMotionLockJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    base.assert(sim.type == c.b3_motionLockJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.motionLockJoint;
    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const quatA = c.b3MulQuat(stateA.deltaRotation, joint.frameA.q);

    var massScale: f32 = 1.0;
    var impulseScale: f32 = 0.0;
    if (useBias) {
        massScale = sim.constraintSoftness.massScale;
        impulseScale = sim.constraintSoftness.impulseScale;
    }

    if (joint.lockRotationXY and sim.fixedRotation == false) {
        var quatB = c.b3MulQuat(stateB.deltaRotation, joint.frameB.q);
        if (c.b3DotQuat(quatA, quatB) < 0.0) {
            quatB = c.b3NegateQuat(quatB);
        }

        const relQ = c.b3InvMulQuat(quatA, quatB);

        const perp = computePerpAxes(quatA, relQ);
        const perpAxisX = perp.x;
        const perpAxisY = perp.y;
        joint.perpAxisX = perpAxisX;
        joint.perpAxisY = perpAxisY;

        var bias = c.b3Vec2{ .x = 0.0, .y = 0.0 };
        if (useBias) {
            const rate = sim.constraintSoftness.biasRate;
            bias = .{ .x = rate * relQ.v.x, .y = rate * relQ.v.y };
        }

        // Block solver to constrain rotation.
        const invInertiaSum = c.b3AddMM(iA, iB);
        const kx = c.b3MulMV(invInertiaSum, perpAxisX);
        const ky = c.b3MulMV(invInertiaSum, perpAxisY);
        const kxx = c.b3Dot(perpAxisX, kx);
        const kxy = c.b3Dot(perpAxisY, kx);
        const kyy = c.b3Dot(perpAxisY, ky);
        const k = c.b3Matrix2{ .cx = .{ .x = kxx, .y = kxy }, .cy = .{ .x = kxy, .y = kyy } };

        const wRel = c.b3Sub(wB, wA);
        const cdot = c.b3Vec2{ .x = c.b3Dot(wRel, perpAxisX) + bias.x, .y = c.b3Dot(wRel, perpAxisY) + bias.y };
        const solution = c.b3Solve2(k, cdot);

        const oldImpulse = joint.angularImpulse;
        const impulse = c.b3Vec2{
            .x = -massScale * solution.x - impulseScale * oldImpulse.x,
            .y = -massScale * solution.y - impulseScale * oldImpulse.y,
        };
        joint.angularImpulse = c.b3Add2(oldImpulse, impulse);

        const angularImpulse = c.b3Blend2(impulse.x, perpAxisX, impulse.y, perpAxisY);
        wA = c.b3Sub(wA, c.b3MulMV(iA, angularImpulse));
        wB = c.b3Add(wB, c.b3MulMV(iB, angularImpulse));
    }

    // The locked axes, packed: solver row i constrains frame axis axisIndices[i].
    var axisIndices: [3]usize = undefined;
    var count: usize = 0;
    for (joint.lockLinear, 0..) |locked, i| {
        if (locked) {
            axisIndices[count] = i;
            count += 1;
        }
    }

    if (count > 0) {
        const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
        const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);
        const d = separation(joint, stateA, stateB, rA, rB);
        const rAd = c.b3Add(rA, d);

        const frameAxes = c.b3MakeMatrixFromQuat(quatA);
        const allAxes = [3]c.b3Vec3{ frameAxes.cx, frameAxes.cy, frameAxes.cz };

        const vRel = c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), c.b3Add(vA, c.b3Cross(wA, rAd)));
        const biasRate: f32 = if (useBias) sim.constraintSoftness.biasRate else 0.0;

        var axes: [3]c.b3Vec3 = undefined;
        var sA: [3]c.b3Vec3 = undefined;
        var sB: [3]c.b3Vec3 = undefined;
        var rhs: [3]f32 = undefined;
        var oldImpulses = [3]f32{ joint.linearImpulse.x, joint.linearImpulse.y, joint.linearImpulse.z };
        var impulses = [3]f32{ 0.0, 0.0, 0.0 };

        for (0..count) |i| {
            const axis = allAxes[axisIndices[i]];
            axes[i] = axis;
            sA[i] = c.b3Cross(rAd, axis);
            sB[i] = c.b3Cross(rB, axis);
            rhs[i] = c.b3Dot(vRel, axis) + biasRate * c.b3Dot(d, axis);
        }

        const m = mA + mB;

        if (joint.diagonal) {
            // The block matrix is diagonal. No need to do a matrix inverse.
            const invM: f32 = if (m > 0.0) 1.0 / m else 0.0;
            for (0..count) |i| {
                impulses[i] = -massScale * invM * rhs[i] - impulseScale * oldImpulses[axisIndices[i]];
            }
        } else {
            var kd: [3][3]f32 = undefined;
            for (0..count) |i| {
                const iAsA = c.b3MulMV(iA, sA[i]);
                const iBsB = c.b3MulMV(iB, sB[i]);
                for (i..count) |j| {
                    var k = c.b3Dot(sA[j], iAsA) + c.b3Dot(sB[j], iBsB);
                    if (i == j) {
                        k += m;
                    }
                    kd[i][j] = k;
                    kd[j][i] = k;
                }
            }

            var solution = [3]f32{ 0.0, 0.0, 0.0 };
            if (count == 1) {
                solution[0] = if (kd[0][0] > 0.0) rhs[0] / kd[0][0] else 0.0;
            } else if (count == 2) {
                const k = c.b3Matrix2{ .cx = .{ .x = kd[0][0], .y = kd[1][0] }, .cy = .{ .x = kd[0][1], .y = kd[1][1] } };
                const s = c.b3Solve2(k, .{ .x = rhs[0], .y = rhs[1] });
                solution[0] = s.x;
                solution[1] = s.y;
            } else {
                const k = c.b3Matrix3{
                    .cx = .{ .x = kd[0][0], .y = kd[1][0], .z = kd[2][0] },
                    .cy = .{ .x = kd[0][1], .y = kd[1][1], .z = kd[2][1] },
                    .cz = .{ .x = kd[0][2], .y = kd[1][2], .z = kd[2][2] },
                };
                const s = c.b3Solve3(k, .{ .x = rhs[0], .y = rhs[1], .z = rhs[2] });
                solution[0] = s.x;
                solution[1] = s.y;
                solution[2] = s.z;
            }

            for (0..count) |i| {
                impulses[i] = -massScale * solution[i] - impulseScale * oldImpulses[axisIndices[i]];
            }
        }

        var P = c.b3Vec3_zero;
        var LA = c.b3Vec3_zero;
        var LB = c.b3Vec3_zero;
        for (0..count) |i| {
            oldImpulses[axisIndices[i]] += impulses[i];
            P = c.b3MulAdd(P, impulses[i], axes[i]);
            LA = c.b3MulAdd(LA, impulses[i], sA[i]);
            LB = c.b3MulAdd(LB, impulses[i], sB[i]);
        }

        joint.linearImpulse = .{ .x = oldImpulses[0], .y = oldImpulses[1], .z = oldImpulses[2] };

        vA = c.b3MulSub(vA, mA, P);
        vB = c.b3MulAdd(vB, mB, P);

        if (joint.diagonal == false) {
            wA = c.b3Sub(wA, c.b3MulMV(iA, LA));
            wB = c.b3Add(wB, c.b3MulMV(iB, LB));
        }
    }

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

fn drawRing(draw: *c.b3DebugDraw, frame: c.b3WorldTransform, radius: f32, color: c.b3HexColor) void {
    const sliceCount = 16;

    var v1 = c.b3Vec3{ .x = radius, .y = 0.0, .z = 0.0 };
    for (1..sliceCount + 1) |index| {
        const alpha = 2.0 * c.B3_PI * @as(f32, @floatFromInt(index)) / @as(f32, sliceCount);
        const v2 = c.b3Vec3{ .x = radius * c.b3Cos(alpha), .y = radius * c.b3Sin(alpha), .z = 0.0 };
        draw.DrawSegmentFcn.?(c.b3TransformWorldPoint(frame, v1), c.b3TransformWorldPoint(frame, v2), color, draw.context);
        v1 = v2;
    }
}

pub export fn b3DrawMotionLockJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    const joint = &sim.unnamed_0.motionLockJoint;

    const frameA = c.b3MulWorldTransforms(transformA, sim.localFrameA);
    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);

    const axesA = c.b3MakeMatrixFromQuat(frameA.q);
    const axes = [3]c.b3Vec3{ axesA.cx, axesA.cy, axesA.cz };
    const delta = c.b3SubPos(frameB.p, frameA.p);

    const margin = 0.25 * scale;
    var freeAxes: [3]c.b3Vec3 = undefined;
    var lower: [3]f32 = undefined;
    var upper: [3]f32 = undefined;
    var freeCount: usize = 0;
    var freeDelta = c.b3Vec3_zero;

    for (0..3) |i| {
        if (joint.lockLinear[i]) {
            continue;
        }

        const d = c.b3Dot(delta, axes[i]);
        freeAxes[freeCount] = axes[i];
        lower[freeCount] = c.b3MinFloat(d, 0.0) - margin;
        upper[freeCount] = c.b3MaxFloat(d, 0.0) + margin;
        freeDelta = c.b3MulAdd(freeDelta, d, axes[i]);
        freeCount += 1;
    }

    const lockColor: c.b3HexColor = c.b3_colorOrange;

    if (freeCount == 1) {
        const p1 = c.b3OffsetPos(frameA.p, c.b3MulSV(lower[0], freeAxes[0]));
        const p2 = c.b3OffsetPos(frameA.p, c.b3MulSV(upper[0], freeAxes[0]));
        draw.DrawSegmentFcn.?(p1, p2, lockColor, draw.context);
    } else if (freeCount == 2) {
        const corners = [4]c.b3Pos{
            c.b3OffsetPos(frameA.p, c.b3Blend2(lower[0], freeAxes[0], lower[1], freeAxes[1])),
            c.b3OffsetPos(frameA.p, c.b3Blend2(upper[0], freeAxes[0], lower[1], freeAxes[1])),
            c.b3OffsetPos(frameA.p, c.b3Blend2(upper[0], freeAxes[0], upper[1], freeAxes[1])),
            c.b3OffsetPos(frameA.p, c.b3Blend2(lower[0], freeAxes[0], upper[1], freeAxes[1])),
        };

        for (0..4) |i| {
            draw.DrawSegmentFcn.?(corners[i], corners[(i + 1) % 4], lockColor, draw.context);
        }
    }

    if (freeCount < 3) {
        draw.DrawPointFcn.?(frameA.p, 6.0, lockColor, draw.context);
        draw.DrawSegmentFcn.?(c.b3OffsetPos(frameA.p, freeDelta), frameB.p, c.b3_colorRed, draw.context);
    }

    if (joint.lockRotationXY) {
        const length = 0.2 * scale;
        const axisB = c.b3RotateVector(frameB.q, c.b3Vec3_axisZ);
        draw.DrawSegmentFcn.?(frameA.p, c.b3OffsetPos(frameA.p, c.b3MulSV(length, axes[2])), c.b3_colorYellow, draw.context);
        drawRing(draw, frameA, 0.5 * length, c.b3_colorYellow);
        draw.DrawSegmentFcn.?(frameB.p, c.b3OffsetPos(frameB.p, c.b3MulSV(length, axisB)), c.b3_colorViolet, draw.context);
    }

    draw.DrawPointFcn.?(frameB.p, 8.0, c.b3_colorViolet, draw.context);
}
