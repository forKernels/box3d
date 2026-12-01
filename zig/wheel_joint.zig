//! Port of src/wheel_joint.c.
const base = @import("base.zig");
const array = @import("array.zig");
const util = @import("joint_util.zig");
const c = base.c;

pub export fn b3WheelJoint_EnableSuspension(jointId: c.b3JointId, enableSpring: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointEnableSuspension", .{ jointId, enableSpring });
    const joint = &util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint;

    if (enableSpring != joint.enableSuspensionSpring) {
        joint.enableSuspensionSpring = enableSpring;
        joint.suspensionSpringImpulse = 0.0;
    }
}

pub export fn b3WheelJoint_IsSuspensionEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.enableSuspensionSpring;
}

pub export fn b3WheelJoint_SetSuspensionHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz), "b3IsValidFloat( hertz )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetSuspensionHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.suspensionHertz = hertz;
}

pub export fn b3WheelJoint_GetSuspensionHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.suspensionHertz;
}

pub export fn b3WheelJoint_SetSuspensionDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio), "b3IsValidFloat( dampingRatio )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetSuspensionDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.suspensionDampingRatio = dampingRatio;
}

pub export fn b3WheelJoint_GetSuspensionDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.suspensionDampingRatio;
}

pub export fn b3WheelJoint_EnableSuspensionLimit(jointId: c.b3JointId, enableLimit: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointEnableSuspensionLimit", .{ jointId, enableLimit });
    const joint = &util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint;
    if (joint.enableSuspensionLimit != enableLimit) {
        joint.lowerSuspensionImpulse = 0.0;
        joint.upperSuspensionImpulse = 0.0;
        joint.enableSuspensionLimit = enableLimit;
    }
}

pub export fn b3WheelJoint_IsSuspensionLimitEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.enableSuspensionLimit;
}

pub export fn b3WheelJoint_GetLowerSuspensionLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.lowerSuspensionLimit;
}

pub export fn b3WheelJoint_GetUpperSuspensionLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.upperSuspensionLimit;
}

pub export fn b3WheelJoint_SetSuspensionLimits(jointId: c.b3JointId, lower: f32, upper: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(lower), "b3IsValidFloat( lower )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(upper), "b3IsValidFloat( upper )", @src().fn_name)) return;
    if (!util.checkInput(lower <= upper, "lower <= upper", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetSuspensionLimits", .{ jointId, lower, upper });
    const joint = &util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint;
    if (lower != joint.lowerSuspensionLimit or upper != joint.upperSuspensionLimit) {
        joint.lowerSuspensionLimit = lower;
        joint.upperSuspensionLimit = upper;
        joint.lowerSuspensionImpulse = 0.0;
        joint.upperSuspensionImpulse = 0.0;
    }
}

pub export fn b3WheelJoint_EnableSpinMotor(jointId: c.b3JointId, enableMotor: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointEnableSpinMotor", .{ jointId, enableMotor });
    const joint = &util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint;
    if (joint.enableSpinMotor != enableMotor) {
        joint.spinImpulse = 0.0;
        joint.enableSpinMotor = enableMotor;
    }
}

pub export fn b3WheelJoint_IsSpinMotorEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.enableSpinMotor;
}

pub export fn b3WheelJoint_SetSpinMotorSpeed(jointId: c.b3JointId, motorSpeed: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(motorSpeed), "b3IsValidFloat( motorSpeed )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetSpinMotorSpeed", .{ jointId, motorSpeed });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.spinSpeed = motorSpeed;
}

pub export fn b3WheelJoint_GetSpinMotorSpeed(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.spinSpeed;
}

pub export fn b3WheelJoint_SetMaxSpinTorque(jointId: c.b3JointId, torque: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(torque), "b3IsValidFloat( torque )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetMaxSpinTorque", .{ jointId, torque });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.maxSpinTorque = torque;
}

pub export fn b3WheelJoint_GetMaxSpinTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.maxSpinTorque;
}

pub export fn b3WheelJoint_EnableSteering(jointId: c.b3JointId, flag: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointEnableSteering", .{ jointId, flag });
    const joint = &util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint;
    if (joint.enableSteering != flag) {
        joint.angularImpulse = .{ .x = 0.0, .y = 0.0 };
        joint.steeringSpringImpulse = 0.0;
        joint.lowerSteeringImpulse = 0.0;
        joint.upperSteeringImpulse = 0.0;
        joint.enableSteering = flag;
    }
}

pub export fn b3WheelJoint_IsSteeringEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.enableSteering;
}

pub export fn b3WheelJoint_SetSteeringHertz(jointId: c.b3JointId, hertz: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(hertz), "b3IsValidFloat( hertz )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetSteeringHertz", .{ jointId, hertz });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.steeringHertz = hertz;
}

pub export fn b3WheelJoint_GetSteeringHertz(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.steeringHertz;
}

pub export fn b3WheelJoint_SetSteeringDampingRatio(jointId: c.b3JointId, dampingRatio: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(dampingRatio), "b3IsValidFloat( dampingRatio )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetSteeringDampingRatio", .{ jointId, dampingRatio });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.steeringDampingRatio = dampingRatio;
}

pub export fn b3WheelJoint_GetSteeringDampingRatio(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.steeringDampingRatio;
}

pub export fn b3WheelJoint_SetMaxSteeringTorque(jointId: c.b3JointId, maxTorque: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(maxTorque), "b3IsValidFloat( maxTorque )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetMaxSteeringTorque", .{ jointId, maxTorque });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.maxSteeringTorque = maxTorque;
}

pub export fn b3WheelJoint_GetMaxSteeringTorque(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.maxSteeringTorque;
}

pub export fn b3WheelJoint_EnableSteeringLimit(jointId: c.b3JointId, flag: bool) void {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointEnableSteeringLimit", .{ jointId, flag });
    const joint = &util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint;
    if (joint.enableSteeringLimit != flag) {
        joint.lowerSteeringImpulse = 0.0;
        joint.upperSteeringImpulse = 0.0;
        joint.enableSteeringLimit = flag;
    }
}

pub export fn b3WheelJoint_IsSteeringLimitEnabled(jointId: c.b3JointId) bool {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.enableSteeringLimit;
}

pub export fn b3WheelJoint_GetLowerSteeringLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.lowerSteeringLimit;
}

pub export fn b3WheelJoint_GetUpperSteeringLimit(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.upperSteeringLimit;
}

pub export fn b3WheelJoint_SetSteeringLimits(jointId: c.b3JointId, lowerRadians: f32, upperRadians: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(lowerRadians), "b3IsValidFloat( lowerRadians )", @src().fn_name)) return;
    if (!util.checkInput(c.b3IsValidFloat(upperRadians), "b3IsValidFloat( upperRadians )", @src().fn_name)) return;
    if (!util.checkInput(lowerRadians <= upperRadians, "lowerRadians <= upperRadians", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetSteeringLimits", .{ jointId, lowerRadians, upperRadians });
    const joint = &util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint;
    joint.lowerSteeringLimit = lowerRadians;
    joint.upperSteeringLimit = upperRadians;
}

pub export fn b3WheelJoint_SetTargetSteeringAngle(jointId: c.b3JointId, radians: f32) void {
    if (!util.checkInput(c.b3IsValidFloat(radians), "b3IsValidFloat( radians )", @src().fn_name)) return;

    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    util.rec(world, "WheelJointSetTargetSteeringAngle", .{ jointId, radians });
    util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.targetSteeringAngle = radians;
}

pub export fn b3WheelJoint_GetTargetSteeringAngle(jointId: c.b3JointId) f32 {
    return util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.targetSteeringAngle;
}

pub export fn b3WheelJoint_GetSpinSpeed(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_wheelJoint);

    const idA = sim.bodyIdA;
    const idB = sim.bodyIdB;

    const bodyA = array.get(&world.bodies, idA);
    const bodyB = array.get(&world.bodies, idB);

    const setB: *c.b3SolverSet = c.b3GetSolverSet(world, bodyB.setIndex);
    const localIndexB = bodyB.localIndex;
    const bodySimB = array.get(&setB.bodySims, localIndexB);

    const quatB = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    const spinAxis = c.b3RotateVector(quatB, c.b3Vec3_axisZ);

    var wA = c.b3Vec3_zero;
    const stateA: ?*c.b3BodyState = c.b3GetBodyState(world, bodyA);
    if (stateA) |s| {
        wA = s.angularVelocity;
    }

    var wB = c.b3Vec3_zero;
    const stateB: ?*c.b3BodyState = c.b3GetBodyState(world, bodyB);
    if (stateB) |s| {
        wB = s.angularVelocity;
    }

    return c.b3Dot(c.b3Sub(wB, wA), spinAxis);
}

pub export fn b3WheelJoint_GetSpinTorque(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return world.inv_h * util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.spinImpulse;
}

pub export fn b3WheelJoint_GetSteeringAngle(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    const sim = util.sim(jointId, c.b3_wheelJoint);

    const idA = sim.bodyIdA;
    const idB = sim.bodyIdB;

    const bodyA = array.get(&world.bodies, idA);
    const bodyB = array.get(&world.bodies, idB);

    const setA: *c.b3SolverSet = c.b3GetSolverSet(world, bodyA.setIndex);
    const setB: *c.b3SolverSet = c.b3GetSolverSet(world, bodyB.setIndex);

    const localIndexA = bodyA.localIndex;
    const localIndexB = bodyB.localIndex;

    const bodySimA = array.get(&setA.bodySims, localIndexA);
    const bodySimB = array.get(&setB.bodySims, localIndexB);

    const quatA = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    const quatB = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);

    const matrixA = c.b3MakeMatrixFromQuat(quatA);
    const matrixB = c.b3MakeMatrixFromQuat(quatB);

    // Twist around x-axis
    const cs = c.b3Dot(matrixB.cz, matrixA.cz);
    const ss = -c.b3Dot(matrixB.cz, matrixA.cy);

    return util.atan2(ss, cs);
}

pub export fn b3WheelJoint_GetSteeringTorque(jointId: c.b3JointId) f32 {
    const world: *c.b3World = c.b3GetWorld(jointId.world0);
    return world.inv_h * util.sim(jointId, c.b3_wheelJoint).unnamed_0.wheelJoint.steeringSpringImpulse;
}

pub export fn b3GetWheelJointForce(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const joint = &sim.unnamed_0.wheelJoint;

    // impulse in joint space
    const impulse = c.b3Vec3{
        .x = joint.suspensionSpringImpulse + joint.lowerSuspensionImpulse - joint.upperSuspensionImpulse,
        .y = joint.linearImpulse.x,
        .z = joint.linearImpulse.y,
    };

    // convert impulse to force
    var force = c.b3MulSV(world.inv_h, impulse);

    // convert to body space
    force = c.b3RotateVector(sim.localFrameA.q, force);

    // convert to world space
    force = c.b3RotateVector(transformA.q, force);
    return force;
}

pub export fn b3GetWheelJointTorque(world: *c.b3World, sim: *c.b3JointSim) c.b3Vec3 {
    base.assert(sim.type == c.b3_wheelJoint);

    const joint = &sim.unnamed_0.wheelJoint;

    const transformA = c.b3GetBodyTransform(world, sim.bodyIdA);
    const transformB = c.b3GetBodyTransform(world, sim.bodyIdB);
    const quatA = c.b3MulQuat(transformA.q, sim.localFrameA.q);
    var quatB = c.b3MulQuat(transformB.q, sim.localFrameB.q);
    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        quatB = c.b3NegateQuat(quatB);
    }

    const matrixA = c.b3MakeMatrixFromQuat(quatA);
    const matrixB = c.b3MakeMatrixFromQuat(quatB);
    const spinAxis = matrixB.cz;

    var impulse: c.b3Vec3 = undefined;
    if (joint.enableSteering) {
        const cs = c.b3Dot(matrixB.cz, matrixA.cz);
        const ss = -c.b3Dot(matrixB.cz, matrixA.cy);
        var den = cs * cs + ss * ss;
        den = if (den > 0.0) 1.0 / den else 0.0;
        const steeringAxis = c.b3MulSV(den, c.b3Cross(matrixB.cz, c.b3Sub(c.b3MulSV(-cs, matrixA.cy), c.b3MulSV(ss, matrixA.cz))));

        const perpAxis = c.b3Cross(spinAxis, matrixA.cx);
        const steeringImpulse = joint.steeringSpringImpulse + joint.lowerSteeringImpulse - joint.upperSteeringImpulse;
        impulse = c.b3Blend3(joint.angularImpulse.x, perpAxis, joint.spinImpulse, spinAxis, steeringImpulse, steeringAxis);
    } else {
        const relQ = c.b3InvMulQuat(quatA, quatB);
        const perpAxisX = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisX), c.b3Cross(relQ.v, c.b3Vec3_axisX))));
        const perpAxisY = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisY), c.b3Cross(relQ.v, c.b3Vec3_axisY))));
        impulse = c.b3Blend3(joint.angularImpulse.x, perpAxisX, joint.angularImpulse.y, perpAxisY, joint.spinImpulse, spinAxis);
    }

    return c.b3MulSV(world.inv_h, impulse);
}

// See constraints.pdf

pub export fn b3PrepareWheelJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_wheelJoint);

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

    const joint = &sim.unnamed_0.wheelJoint;

    joint.indexA = bodies.indexA;
    joint.indexB = bodies.indexB;

    // Compute joint anchor frames with world space rotation, relative to center of mass
    joint.frameA.q = c.b3MulQuat(bodySimA.transform.q, sim.localFrameA.q);
    joint.frameA.p = c.b3RotateVector(bodySimA.transform.q, c.b3Sub(sim.localFrameA.p, bodySimA.localCenter));
    joint.frameB.q = c.b3MulQuat(bodySimB.transform.q, sim.localFrameB.q);
    joint.frameB.p = c.b3RotateVector(bodySimB.transform.q, c.b3Sub(sim.localFrameB.p, bodySimB.localCenter));

    // Compute the initial center delta. Incremental position updates are relative to this.
    joint.deltaCenter = c.b3SubPos(bodySimB.center, bodySimA.center);

    const rA = joint.frameA.p;
    const rB = joint.frameB.p;

    const matrixA = c.b3MakeMatrixFromQuat(joint.frameA.q);
    const matrixB = c.b3MakeMatrixFromQuat(joint.frameB.q);

    // todo use fresh effective masses in the sub-step to avoid divergence like I saw for the prismatic joint

    {
        const suspensionAxis = matrixA.cx;
        const rAn = c.b3Cross(rA, suspensionAxis);
        const rBn = c.b3Cross(rB, suspensionAxis);

        const k = sim.invMassA + sim.invMassB + c.b3Dot(rAn, c.b3MulMV(sim.invIA, rAn)) + c.b3Dot(rBn, c.b3MulMV(sim.invIB, rBn));
        joint.suspensionMass = if (k > 0.0) 1.0 / k else 0.0;
    }

    joint.suspensionSoftness = c.b3MakeSoft(joint.suspensionHertz, joint.suspensionDampingRatio, context.h);
    joint.steeringSoftness = c.b3MakeSoft(joint.steeringHertz, joint.steeringDampingRatio, context.h);

    {
        // Rotation axis is the z-axis of body A.
        const spinAxis = matrixB.cz;
        const k = c.b3Dot(spinAxis, c.b3MulMV(invInertiaSum, spinAxis));
        joint.spinMass = if (k > 0.0) 1.0 / k else 0.0;
    }

    {
        // Twist constraint around x-axis
        const cs = c.b3Dot(matrixB.cz, matrixA.cz);
        const ss = -c.b3Dot(matrixB.cz, matrixA.cy);
        var den = cs * cs + ss * ss;
        den = if (den > 0.0) 1.0 / den else 0.0;
        const steeringAxis = c.b3MulSV(den, c.b3Cross(matrixB.cz, c.b3Sub(c.b3MulSV(-cs, matrixA.cy), c.b3MulSV(ss, matrixA.cz))));

        const k = c.b3Dot(steeringAxis, c.b3MulMV(invInertiaSum, steeringAxis));
        joint.steeringMass = if (k > 0.0) 1.0 / k else 0.0;
    }

    if (context.enableWarmStarting == false) {
        joint.linearImpulse = .{ .x = 0.0, .y = 0.0 };
        joint.angularImpulse = .{ .x = 0.0, .y = 0.0 };
        joint.spinImpulse = 0.0;
        joint.suspensionSpringImpulse = 0.0;
        joint.lowerSuspensionImpulse = 0.0;
        joint.upperSuspensionImpulse = 0.0;
        joint.steeringSpringImpulse = 0.0;
        joint.lowerSteeringImpulse = 0.0;
        joint.upperSteeringImpulse = 0.0;
    } else if (sim.fixedRotation) {
        joint.angularImpulse = .{ .x = 0.0, .y = 0.0 };
        joint.spinImpulse = 0.0;
        joint.steeringSpringImpulse = 0.0;
        joint.lowerSteeringImpulse = 0.0;
        joint.upperSteeringImpulse = 0.0;
    }
}

pub export fn b3WarmStartWheelJoint(sim: *c.b3JointSim, context: *c.b3StepContext) void {
    base.assert(sim.type == c.b3_wheelJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.wheelJoint;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    const d = c.b3Add(c.b3Add(c.b3Sub(stateB.deltaPosition, stateA.deltaPosition), joint.deltaCenter), c.b3Sub(rB, rA));

    const quatA = c.b3MulQuat(stateA.deltaRotation, joint.frameA.q);
    var quatB = c.b3MulQuat(stateB.deltaRotation, joint.frameB.q);
    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        // this keeps the rotation angle in the range [-pi, pi]
        quatB = c.b3NegateQuat(quatB);
    }

    const matrixA = c.b3MakeMatrixFromQuat(quatA);
    const matrixB = c.b3MakeMatrixFromQuat(quatB);

    const sAx = c.b3Cross(c.b3Add(d, rA), matrixA.cx);
    const sBx = c.b3Cross(rB, matrixA.cx);
    const sAy = c.b3Cross(c.b3Add(d, rA), matrixA.cy);
    const sBy = c.b3Cross(rB, matrixA.cy);
    const sAz = c.b3Cross(c.b3Add(d, rA), matrixA.cz);
    const sBz = c.b3Cross(rB, matrixA.cz);

    const suspensionImpulse = joint.suspensionSpringImpulse + joint.lowerSuspensionImpulse - joint.upperSuspensionImpulse;

    const linearImpulseY = joint.linearImpulse.x;
    const linearImpulseZ = joint.linearImpulse.y;
    const angularImpulseX = joint.angularImpulse.x;
    const angularImpulseY = joint.angularImpulse.y;

    const linearImpulse = c.b3Blend3(suspensionImpulse, matrixA.cx, linearImpulseY, matrixA.cy, linearImpulseZ, matrixA.cz);
    const angularImpulseA = c.b3Blend3(suspensionImpulse, sAx, linearImpulseY, sAy, linearImpulseZ, sAz);
    const angularImpulseB = c.b3Blend3(suspensionImpulse, sBx, linearImpulseY, sBy, linearImpulseZ, sBz);
    var angularImpulse: c.b3Vec3 = undefined;

    const spinAxis = matrixB.cz;

    if (joint.enableSteering) {
        // Twist constraint around x-axis
        const cs = c.b3Dot(matrixB.cz, matrixA.cz);
        const ss = -c.b3Dot(matrixB.cz, matrixA.cy);
        var den = cs * cs + ss * ss;
        den = if (den > 0.0) 1.0 / den else 0.0;
        const steeringAxis = c.b3MulSV(den, c.b3Cross(matrixB.cz, c.b3Sub(c.b3MulSV(-cs, matrixA.cy), c.b3MulSV(ss, matrixA.cz))));

        const perpAxis = c.b3Cross(spinAxis, matrixA.cx);
        const steeringImpulse = joint.steeringSpringImpulse + joint.lowerSteeringImpulse - joint.upperSteeringImpulse;
        angularImpulse = c.b3Blend3(angularImpulseX, perpAxis, joint.spinImpulse, spinAxis, steeringImpulse, steeringAxis);
    } else {
        const relQ = c.b3InvMulQuat(quatA, quatB);
        const perpAxisX = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisX), c.b3Cross(relQ.v, c.b3Vec3_axisX))));
        const perpAxisY = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisY), c.b3Cross(relQ.v, c.b3Vec3_axisY))));
        angularImpulse = c.b3Blend3(angularImpulseX, perpAxisX, angularImpulseY, perpAxisY, joint.spinImpulse, spinAxis);
    }

    if (stateA.flags & @as(u32, c.b3_dynamicFlag) != 0) {
        stateA.linearVelocity = c.b3MulSub(stateA.linearVelocity, mA, linearImpulse);
        stateA.angularVelocity = c.b3Sub(stateA.angularVelocity, c.b3MulMV(iA, c.b3Add(angularImpulseA, angularImpulse)));
    }

    if (stateB.flags & @as(u32, c.b3_dynamicFlag) != 0) {
        stateB.linearVelocity = c.b3MulAdd(stateB.linearVelocity, mB, linearImpulse);
        stateB.angularVelocity = c.b3Add(stateB.angularVelocity, c.b3MulMV(iB, c.b3Add(angularImpulseB, angularImpulse)));
    }
}

pub export fn b3SolveWheelJoint(sim: *c.b3JointSim, context: *c.b3StepContext, useBias: bool) void {
    base.assert(sim.type == c.b3_wheelJoint);

    const mA = sim.invMassA;
    const mB = sim.invMassB;
    const iA = sim.invIA;
    const iB = sim.invIB;

    // dummy state for static bodies
    var dummyState = c.b3_identityBodyState;

    const joint = &sim.unnamed_0.wheelJoint;

    const stateA = util.state(context, joint.indexA, &dummyState);
    const stateB = util.state(context, joint.indexB, &dummyState);

    var vA = stateA.linearVelocity;
    var wA = stateA.angularVelocity;
    var vB = stateB.linearVelocity;
    var wB = stateB.angularVelocity;

    const fixedRotation = sim.fixedRotation;

    // current anchors
    const rA = c.b3RotateVector(stateA.deltaRotation, joint.frameA.p);
    const rB = c.b3RotateVector(stateB.deltaRotation, joint.frameB.p);

    const quatA = c.b3MulQuat(stateA.deltaRotation, joint.frameA.q);
    var quatB = c.b3MulQuat(stateB.deltaRotation, joint.frameB.q);

    if (c.b3DotQuat(quatA, quatB) < 0.0) {
        // this keeps the rotation angle in the range [-pi, pi]
        quatB = c.b3NegateQuat(quatB);
    }

    const relQ = c.b3InvMulQuat(quatA, quatB);
    const matrixA = c.b3MakeMatrixFromQuat(quatA);
    const matrixB = c.b3MakeMatrixFromQuat(quatB);

    // b3Vec3 spinAxis = b3RotateVector( quatB, b3Vec3_axisZ );

    const d = c.b3Add(c.b3Add(c.b3Sub(stateB.deltaPosition, stateA.deltaPosition), joint.deltaCenter), c.b3Sub(rB, rA));
    const sAx = c.b3Cross(c.b3Add(d, rA), matrixA.cx);
    const sBx = c.b3Cross(rB, matrixA.cx);
    const sAy = c.b3Cross(c.b3Add(d, rA), matrixA.cy);
    const sBy = c.b3Cross(rB, matrixA.cy);
    const sAz = c.b3Cross(c.b3Add(d, rA), matrixA.cz);
    const sBz = c.b3Cross(rB, matrixA.cz);

    const translation = c.b3Dot(matrixA.cx, d);

    // Steering param ib = cz_b, ia = cz_a, ja = -cy_a
    const cs = c.b3Dot(matrixB.cz, matrixA.cz);
    const ss = -c.b3Dot(matrixB.cz, matrixA.cy);
    var den = cs * cs + ss * ss;
    den = if (den > 0.0) 1.0 / den else 0.0;
    const steeringAxis = c.b3MulSV(den, c.b3Cross(matrixB.cz, c.b3Sub(c.b3MulSV(-cs, matrixA.cy), c.b3MulSV(ss, matrixA.cz))));

    // motor constraint
    if (joint.enableSpinMotor and fixedRotation == false) {
        const spinAxis = matrixB.cz;
        const cdot = c.b3Dot(c.b3Sub(wB, wA), spinAxis) - joint.spinSpeed;
        var impulse = -joint.spinMass * cdot;
        const oldImpulse = joint.spinImpulse;
        const maxImpulse = context.h * joint.maxSpinTorque;
        joint.spinImpulse = c.b3ClampFloat(joint.spinImpulse + impulse, -maxImpulse, maxImpulse);
        impulse = joint.spinImpulse - oldImpulse;

        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3MulSV(impulse, spinAxis)));
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3MulSV(impulse, spinAxis)));
    }

    // suspension
    if (joint.enableSuspensionSpring) {
        // This is a real spring and should be applied even during relax
        const C = translation;
        const bias = joint.suspensionSoftness.biasRate * C;
        const massScale = joint.suspensionSoftness.massScale;
        const impulseScale = joint.suspensionSoftness.impulseScale;

        const cdot = c.b3Dot(matrixA.cx, c.b3Sub(vB, vA)) + c.b3Dot(sBx, wB) - c.b3Dot(sAx, wA);
        const impulse = -massScale * joint.suspensionMass * (cdot + bias) - impulseScale * joint.suspensionSpringImpulse;
        joint.suspensionSpringImpulse += impulse;

        const linearImpulse = c.b3MulSV(impulse, matrixA.cx);
        const angularImpulseA = c.b3MulSV(impulse, sAx);
        const angularImpulseB = c.b3MulSV(impulse, sBx);

        vA = c.b3MulSub(vA, mA, linearImpulse);
        wA = c.b3Sub(wA, c.b3MulMV(iA, angularImpulseA));
        vB = c.b3MulAdd(vB, mB, linearImpulse);
        wB = c.b3Add(wB, c.b3MulMV(iB, angularImpulseB));
    }

    // steering
    if (joint.enableSteering and fixedRotation == false) {
        const steeringAngle = util.atan2(ss, cs);

        {
            // This is a real spring and should be applied even during relax
            const C = c.b3UnwindAngle(steeringAngle - joint.targetSteeringAngle);
            const bias = joint.steeringSoftness.biasRate * C;
            const massScale = joint.steeringSoftness.massScale;
            const impulseScale = joint.steeringSoftness.impulseScale;

            const cdot = c.b3Dot(steeringAxis, c.b3Sub(wB, wA));
            const oldImpulse = joint.steeringSpringImpulse;
            var impulse = -massScale * joint.steeringMass * (cdot + bias) - impulseScale * oldImpulse;
            const maxImpulse = context.h * joint.maxSteeringTorque;
            joint.steeringSpringImpulse = c.b3ClampFloat(oldImpulse + impulse, -maxImpulse, maxImpulse);
            impulse = joint.steeringSpringImpulse - oldImpulse;

            wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3MulSV(impulse, steeringAxis)));
            wB = c.b3Add(wB, c.b3MulMV(iB, c.b3MulSV(impulse, steeringAxis)));
        }

        if (joint.enableSteeringLimit) {
            // Lower limit
            {
                const C = steeringAngle - joint.lowerSteeringLimit;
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

                const cdot = c.b3Dot(steeringAxis, c.b3Sub(wB, wA));
                const oldImpulse = joint.lowerSteeringImpulse;
                var impulse = -massScale * joint.steeringMass * (cdot + bias) - impulseScale * oldImpulse;
                joint.lowerSteeringImpulse = c.b3MaxFloat(oldImpulse + impulse, 0.0);
                impulse = joint.lowerSteeringImpulse - oldImpulse;

                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3MulSV(impulse, steeringAxis)));
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3MulSV(impulse, steeringAxis)));
            }

            // Upper limit
            // Note: signs are flipped to keep c positive when the constraint is satisfied.
            // This also keeps the impulse positive when the limit is active.
            {
                // sign flipped
                const C = joint.upperSteeringLimit - steeringAngle;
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

                // sign flipped on cdot
                const cdot = c.b3Dot(steeringAxis, c.b3Sub(wA, wB));
                const oldImpulse = joint.upperSteeringImpulse;
                var impulse = -massScale * joint.steeringMass * (cdot + bias) - impulseScale * oldImpulse;
                joint.upperSteeringImpulse = c.b3MaxFloat(oldImpulse + impulse, 0.0);
                impulse = joint.upperSteeringImpulse - oldImpulse;

                // sign flipped on applied impulse
                wA = c.b3Add(wA, c.b3MulMV(iA, c.b3MulSV(impulse, steeringAxis)));
                wB = c.b3Sub(wB, c.b3MulMV(iB, c.b3MulSV(impulse, steeringAxis)));
            }
        }
    }

    if (joint.enableSuspensionLimit) {
        // Lower limit
        {
            const C = translation - joint.lowerSuspensionLimit;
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

            const cdot = c.b3Dot(matrixA.cx, c.b3Sub(vB, vA)) + c.b3Dot(sBx, wB) - c.b3Dot(sAx, wA);
            var impulse = -massScale * joint.suspensionMass * (cdot + bias) - impulseScale * joint.lowerSuspensionImpulse;
            const oldImpulse = joint.lowerSuspensionImpulse;
            joint.lowerSuspensionImpulse = c.b3MaxFloat(oldImpulse + impulse, 0.0);
            impulse = joint.lowerSuspensionImpulse - oldImpulse;

            const linearImpulse = c.b3MulSV(impulse, matrixA.cx);
            const angularImpulseA = c.b3MulSV(impulse, sAx);
            const angularImpulseB = c.b3MulSV(impulse, sBx);

            vA = c.b3MulSub(vA, mA, linearImpulse);
            wA = c.b3Sub(wA, c.b3MulMV(iA, angularImpulseA));
            vB = c.b3MulAdd(vB, mB, linearImpulse);
            wB = c.b3Add(wB, c.b3MulMV(iB, angularImpulseB));
        }

        // Upper limit
        // Note: signs are flipped to keep c positive when the constraint is satisfied.
        // This also keeps the impulse positive when the limit is active.
        {
            // sign flipped
            const C = joint.upperSuspensionLimit - translation;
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

            // sign flipped on cdot
            const cdot = c.b3Dot(matrixA.cx, c.b3Sub(vA, vB)) + c.b3Dot(sAx, wA) - c.b3Dot(sBx, wB);
            var impulse = -massScale * joint.suspensionMass * (cdot + bias) - impulseScale * joint.upperSuspensionImpulse;
            const oldImpulse = joint.upperSuspensionImpulse;
            joint.upperSuspensionImpulse = c.b3MaxFloat(oldImpulse + impulse, 0.0);
            impulse = joint.upperSuspensionImpulse - oldImpulse;

            const linearImpulse = c.b3MulSV(impulse, matrixA.cx);
            const angularImpulseA = c.b3MulSV(impulse, sAx);
            const angularImpulseB = c.b3MulSV(impulse, sBx);

            // sign flipped on applied impulse
            vA = c.b3MulAdd(vA, mA, linearImpulse);
            wA = c.b3Add(wA, c.b3MulMV(iA, angularImpulseA));
            vB = c.b3MulSub(vB, mB, linearImpulse);
            wB = c.b3Sub(wB, c.b3MulMV(iB, angularImpulseB));
        }
    }

    // Collinearity constraint
    if (fixedRotation == false) {
        if (joint.enableSteering == true) {
            var bias: f32 = 0.0;
            var massScale: f32 = 1.0;
            var impulseScale: f32 = 0.0;
            if (useBias) {
                const C = c.b3Dot(matrixA.cx, matrixB.cz);

                bias = sim.constraintSoftness.biasRate * C;
                massScale = sim.constraintSoftness.massScale;
                impulseScale = sim.constraintSoftness.impulseScale;
            }

            const u = c.b3Cross(matrixB.cz, matrixA.cx);
            const cdot = c.b3Dot(c.b3Sub(wB, wA), u);

            const invInertiaSum = c.b3AddMM(iA, iB);
            const k = c.b3Dot(u, c.b3MulMV(invInertiaSum, u));
            const perpMass: f32 = if (k > 0.0) 1.0 / k else 0.0;

            const deltaImpulse = -massScale * perpMass * (cdot + bias) - impulseScale * joint.angularImpulse.x;
            joint.angularImpulse.x += deltaImpulse;

            wA = c.b3MulSub(wA, deltaImpulse, c.b3MulMV(iA, u));
            wB = c.b3MulAdd(wB, deltaImpulse, c.b3MulMV(iB, u));
        } else {
            var bias = c.b3Vec2{ .x = 0.0, .y = 0.0 };
            var massScale: f32 = 1.0;
            var impulseScale: f32 = 0.0;

            if (useBias) {
                const C = c.b3Vec2{ .x = relQ.v.x, .y = relQ.v.y };
                bias = .{ .x = sim.constraintSoftness.biasRate * C.x, .y = sim.constraintSoftness.biasRate * C.y };
                massScale = sim.constraintSoftness.massScale;
                impulseScale = sim.constraintSoftness.impulseScale;
            }

            // Collinearity constraint as 2-by-2
            const perpAxisX = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisX), c.b3Cross(relQ.v, c.b3Vec3_axisX))));
            const perpAxisY = c.b3MulSV(0.5, c.b3RotateVector(quatA, c.b3Add(c.b3MulSV(relQ.s, c.b3Vec3_axisY), c.b3Cross(relQ.v, c.b3Vec3_axisY))));

            const invInertiaSum = c.b3AddMM(iA, iB);
            const kxx = c.b3Dot(perpAxisX, c.b3MulMV(invInertiaSum, perpAxisX));
            const kyy = c.b3Dot(perpAxisY, c.b3MulMV(invInertiaSum, perpAxisY));
            const kxy = c.b3Dot(perpAxisX, c.b3MulMV(invInertiaSum, perpAxisY));

            const k = c.b3Matrix2{ .cx = .{ .x = kxx, .y = kxy }, .cy = .{ .x = kxy, .y = kyy } };

            const wRel = c.b3Sub(wB, wA);
            const cdot = c.b3Vec2{ .x = c.b3Dot(wRel, perpAxisX), .y = c.b3Dot(wRel, perpAxisY) };
            const oldImpulse = joint.angularImpulse;
            const cdotPlusBias = c.b3Vec2{ .x = cdot.x + bias.x, .y = cdot.y + bias.y };
            const sol = c.b3Solve2(k, cdotPlusBias);
            const deltaImpulse = c.b3Vec2{
                .x = -massScale * sol.x - impulseScale * oldImpulse.x,
                .y = -massScale * sol.y - impulseScale * oldImpulse.y,
            };
            joint.angularImpulse = .{ .x = oldImpulse.x + deltaImpulse.x, .y = oldImpulse.y + deltaImpulse.y };

            const angularImpulse = c.b3Blend2(deltaImpulse.x, perpAxisX, deltaImpulse.y, perpAxisY);
            wA = c.b3Sub(wA, c.b3MulMV(iA, angularImpulse));
            wB = c.b3Add(wB, c.b3MulMV(iB, angularImpulse));
        }
    }

    // Solve point-to-line constraint
    {
        const perpY = matrixA.cy;
        const perpZ = matrixA.cz;

        var bias = c.b3Vec2{ .x = 0.0, .y = 0.0 };
        var massScale: f32 = 1.0;
        var impulseScale: f32 = 0.0;
        if (useBias) {
            const C = c.b3Vec2{ .x = c.b3Dot(perpY, d), .y = c.b3Dot(perpZ, d) };
            bias = .{ .x = sim.constraintSoftness.biasRate * C.x, .y = sim.constraintSoftness.biasRate * C.y };
            massScale = sim.constraintSoftness.massScale;
            impulseScale = sim.constraintSoftness.impulseScale;
        }

        const vRel = c.b3Sub(c.b3Sub(c.b3Add(vB, c.b3Cross(wB, rB)), vA), c.b3Cross(wA, c.b3Add(rA, d)));
        const cdot = c.b3Vec2{ .x = c.b3Dot(perpY, vRel), .y = c.b3Dot(perpZ, vRel) };

        //// K = [(1/m1 + 1/m2) * eye(2) - skew(r1) * invI1 * skew(r1) - skew(r2) * invI2 * skew(r2)]
        ///// Jx = [-perpX, -cross(d + rA, perpX), perpX, cross(rB, perpX)]

        const kyy = mA + mB + c.b3Dot(sAy, c.b3MulMV(iA, sAy)) + c.b3Dot(sBy, c.b3MulMV(iB, sBy));
        const kyz = c.b3Dot(sAy, c.b3MulMV(iA, sAz)) + c.b3Dot(sBy, c.b3MulMV(iB, sBz));
        const kzz = mA + mB + c.b3Dot(sAz, c.b3MulMV(iA, sAz)) + c.b3Dot(sBz, c.b3MulMV(iB, sBz));

        const k = c.b3Matrix2{ .cx = .{ .x = kyy, .y = kyz }, .cy = .{ .x = kyz, .y = kzz } };

        const oldImpulse = joint.linearImpulse;
        const cdotPlusBias = c.b3Vec2{ .x = cdot.x + bias.x, .y = cdot.y + bias.y };
        const sol = c.b3Solve2(k, cdotPlusBias);
        const deltaImpulse = c.b3Vec2{
            .x = -massScale * sol.x - impulseScale * oldImpulse.x,
            .y = -massScale * sol.y - impulseScale * oldImpulse.y,
        };
        joint.linearImpulse = .{ .x = oldImpulse.x + deltaImpulse.x, .y = oldImpulse.y + deltaImpulse.y };

        const linearImpulse = c.b3Blend2(deltaImpulse.x, perpY, deltaImpulse.y, perpZ);

        vA = c.b3MulSub(vA, mA, linearImpulse);
        wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Blend2(deltaImpulse.x, sAy, deltaImpulse.y, sAz)));
        vB = c.b3MulAdd(vB, mB, linearImpulse);
        wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Blend2(deltaImpulse.x, sBy, deltaImpulse.y, sBz)));
    }

    util.storeVelocity(stateA, vA, wA);
    util.storeVelocity(stateB, vB, wB);
}

pub export fn b3DrawWheelJoint(draw: *c.b3DebugDraw, sim: *c.b3JointSim, transformA: c.b3WorldTransform, transformB: c.b3WorldTransform, scale: f32) void {
    base.assert(sim.type == c.b3_wheelJoint);

    const joint = &sim.unnamed_0.wheelJoint;

    const frameA = c.b3MulWorldTransforms(transformA, sim.localFrameA);
    const frameB = c.b3MulWorldTransforms(transformB, sim.localFrameB);

    const matrixA = c.b3MakeMatrixFromQuat(frameA.q);
    const matrixB = c.b3MakeMatrixFromQuat(frameB.q);

    draw.DrawSegmentFcn.?(frameA.p, frameB.p, c.b3_colorBlue, draw.context);

    if (joint.enableSuspensionLimit) {
        const lower = c.b3OffsetPos(frameA.p, c.b3MulSV(joint.lowerSuspensionLimit, matrixA.cx));
        const upper = c.b3OffsetPos(frameA.p, c.b3MulSV(joint.upperSuspensionLimit, matrixA.cx));
        const perp = matrixA.cy;
        draw.DrawSegmentFcn.?(lower, upper, c.b3_colorGray, draw.context);
        draw.DrawSegmentFcn.?(c.b3OffsetPos(lower, c.b3MulSV(-0.1 * scale, perp)), c.b3OffsetPos(lower, c.b3MulSV(0.1 * scale, perp)), c.b3_colorGreen, draw.context);
        draw.DrawSegmentFcn.?(c.b3OffsetPos(upper, c.b3MulSV(-0.1 * scale, perp)), c.b3OffsetPos(upper, c.b3MulSV(0.1 * scale, perp)), c.b3_colorRed, draw.context);
    } else {
        draw.DrawSegmentFcn.?(c.b3OffsetPos(frameA.p, c.b3MulSV(-1.0 * scale, matrixA.cx)), c.b3OffsetPos(frameA.p, c.b3MulSV(1.0 * scale, matrixA.cx)), c.b3_colorGray, draw.context);
    }

    if (joint.enableSteering and joint.enableSteeringLimit) {
        const frame = c.b3WorldTransform{
            .p = frameB.p,
            .q = frameA.q,
        };

        const radius = 0.5 * scale;
        const sliceCount: c_int = 16;
        const lower = joint.lowerSteeringLimit;
        const upper = joint.upperSteeringLimit;

        var cs = c.b3ComputeCosSin(lower);
        const delta = c.b3ComputeCosSin((upper - lower) / @as(f32, @floatFromInt(sliceCount)));
        var vertex1 = c.b3TransformWorldPoint(frame, .{ .x = 0.0, .y = -radius * cs.sine, .z = radius * cs.cosine });

        var index: c_int = 0;
        while (index < sliceCount) : (index += 1) {
            const cosine = delta.cosine * cs.cosine - delta.sine * cs.sine;
            const sine = delta.sine * cs.cosine + delta.cosine * cs.sine;
            cs.cosine = cosine;
            cs.sine = sine;

            const vertex2 = c.b3TransformWorldPoint(frame, .{ .x = 0.0, .y = -radius * cs.sine, .z = radius * cs.cosine });

            if (index == 0) {
                draw.DrawSegmentFcn.?(frame.p, vertex1, c.b3_colorCyan, draw.context);
            }

            if (index == sliceCount - 1) {
                draw.DrawSegmentFcn.?(vertex2, frame.p, c.b3_colorCyan, draw.context);
            }
            draw.DrawSegmentFcn.?(vertex1, vertex2, c.b3_colorCyan, draw.context);

            vertex1 = vertex2;
        }
    }

    draw.DrawSegmentFcn.?(c.b3OffsetPos(frameB.p, c.b3MulSV(-0.5 * scale, matrixB.cz)), c.b3OffsetPos(frameB.p, c.b3MulSV(0.5 * scale, matrixB.cz)), c.b3_colorMagenta, draw.context);

    draw.DrawPointFcn.?(frameA.p, 5.0, c.b3_colorGray, draw.context);
    draw.DrawPointFcn.?(frameB.p, 5.0, c.b3_colorDimGray, draw.context);
}
