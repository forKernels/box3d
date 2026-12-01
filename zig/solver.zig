//! Port of src/solver.c: the graph-colored, staged parallel solver, body
//! finalization, continuous collision, bullets, and the step's joint, hit,
//! sensor and sleep reporting. Tracy zones are not ported: they compile to
//! nothing without BOX3D_PROFILE.
const std = @import("std");
const builtin = @import("builtin");
const base = @import("base.zig");
const array = @import("array.zig");
const atomic = @import("scheduler.zig").atomic;
const c = base.c;

const Vec3 = c.b3Vec3;
const AABB = c.b3AABB;
const World = c.b3World;
const StepContext = c.b3StepContext;
const SolverBlock = c.b3SolverBlock;
const SyncBlock = c.b3SyncBlock;
const SolverStage = c.b3SolverStage;

// these are useful for solver testing
const iterations = 1; // ITERATIONS
const relax_iterations = 1; // RELAX_ITERATIONS

const graph_color_count = c.B3_GRAPH_COLOR_COUNT;
const flt_max = std.math.floatMax(f32);

/// B3_SPECULATIVE_DISTANCE: 4.0f * B3_LINEAR_SLOP, a call translate-c cannot make a constant.
fn speculativeDistance() f32 {
    return 4.0 * (0.005 * c.b3GetLengthUnitsPerMeter());
}

/// B3_VALIDATE
inline fn validate(condition: bool) void {
    if (c.B3_ENABLE_VALIDATION != 0) base.assert(condition);
}

/// ctz.h's b3CTZ64: translate-c leaves it an extern with no definition.
inline fn ctz64(block: u64) u32 {
    return @ctz(block);
}

fn b3Pause() void {
    switch (builtin.cpu.arch) {
        .x86, .x86_64 => asm volatile ("pause"),
        .aarch64, .aarch64_be => asm volatile ("yield" ::: .{ .memory = true }),
        .arm, .armeb, .thumb, .thumbeb => if (comptime std.Target.arm.featureSetHas(builtin.cpu.features, .has_v7)) {
            asm volatile ("yield" ::: .{ .memory = true });
        },
        else => {},
    }
}

// Integrate velocities, apply damping, and gyroscopic torque
fn integrateVelocitiesTask(block: SolverBlock, context: *StepContext) void {
    validate(block.startIndex + block.count <= c.b3GetSolverSet(context.world, c.b3_awakeSet).*.bodyStates.count);

    const states: [*]c.b3BodyState = context.states;
    const sims: [*]c.b3BodySim = context.sims;

    const gravity = context.world.*.gravity;
    const h = context.h;

    const start: usize = @intCast(block.startIndex);
    for (start..start + block.count) |i| {
        const sim = &sims[i];
        const state = &states[i];

        var v = state.linearVelocity;
        var w = state.angularVelocity;

        // Damping math
        // Differential equation: dv/dt + c * v = 0
        // Solution: v(t) = v0 * exp(-c * t)
        // Time step: v(t + dt) = v0 * exp(-c * (t + dt)) = v0 * exp(-c * t) * exp(-c * dt) = v(t) * exp(-c * dt)
        // v2 = exp(-c * dt) * v1
        // Pade approximation:
        // v2 = v1 * 1 / (1 + c * dt)
        const linearDamping = 1.0 / (1.0 + h * sim.linearDamping);
        const angularDamping = 1.0 / (1.0 + h * sim.angularDamping);

        // Gravity scale will be zero for kinematic bodies
        const gravityScale: f32 = if (sim.invMass > 0.0) sim.gravityScale else 0.0;

        const linearVelocityDelta = c.b3Blend2(h * sim.invMass, sim.force, h * gravityScale, gravity);
        v = c.b3MulAdd(linearVelocityDelta, linearDamping, v);

        const angularVelocityDelta = c.b3MulSV(h, c.b3MulMV(sim.invInertiaWorld, sim.torque));
        w = c.b3MulAdd(angularVelocityDelta, angularDamping, w);

        // Gyroscopic torque by solving this nonlinear equation using Newton-Raphson.
        // I * (w2 - w1) + h * cross(w2, I * w2) = 0
        // This is all done in local coordinates where the Jacobian is easier to compute.
        // This improves the simulation of long skinny bodies.
        // If the principal inertia values of I are roughly equal (isotropic) then
        // cross(w2, I * w2) ~= 0, so this can be skipped.
        if ((sim.flags & c.b3_enableGyroscopicTorque) != 0) {
            // Get current rotation.
            const q0 = sim.transform.q;
            const q = c.b3MulQuat(state.deltaRotation, q0);

            // Compute local angular velocity
            const omega1 = c.b3InvRotateVector(q, w);
            var omega2 = omega1;

            // Symmetric inertia tensor: 6 unique entries (column-major). i00 is a Zig type name, so in00.
            const in00 = sim.inertia.cx.x;
            const in01 = sim.inertia.cy.x;
            const in02 = sim.inertia.cz.x;
            const in11 = sim.inertia.cy.y;
            const in12 = sim.inertia.cz.y;
            const in22 = sim.inertia.cz.z;

            for (0..c.B3_GYROSCOPIC_ITERATIONS) |_| {
                const w1 = omega2.x;
                const w2 = omega2.y;
                const w3 = omega2.z;

                // Iw = I * omega2 (shared between residual and Jacobian)
                const Iw1 = in00 * w1 + in01 * w2 + in02 * w3;
                const Iw2 = in01 * w1 + in11 * w2 + in12 * w3;
                const Iw3 = in02 * w1 + in12 * w2 + in22 * w3;

                // Residual: b = I * (omega2 - omega1) + h * cross(omega2, I * omega2)
                const dw = c.b3Sub(omega2, omega1);
                const b: Vec3 = .{
                    .x = in00 * dw.x + in01 * dw.y + in02 * dw.z + h * (w2 * Iw3 - w3 * Iw2),
                    .y = in01 * dw.x + in11 * dw.y + in12 * dw.z + h * (w3 * Iw1 - w1 * Iw3),
                    .z = in02 * dw.x + in12 * dw.y + in22 * dw.z + h * (w1 * Iw2 - w2 * Iw1),
                };

                // Jacobian J = I + h * (skew(omega2) * I - skew(I * omega2))
                // Jacobian derived by Erin Catto, Ph.D. Do not attempt to do this without a Ph.D.
                // Doubled inertia terms above fold into Iw, e.g. row 2 col 1: in00*w3 - in02*w1 - Iw3.
                const J: c.b3Matrix3 = .{
                    .cx = .{
                        .x = in00 + h * (w2 * in02 - w3 * in01),
                        .y = in01 + h * (w3 * in00 - w1 * in02 - Iw3),
                        .z = in02 + h * (w1 * in01 - w2 * in00 + Iw2),
                    },
                    .cy = .{
                        .x = in01 + h * (w2 * in12 - w3 * in11 + Iw3),
                        .y = in11 + h * (w3 * in01 - w1 * in12),
                        .z = in12 + h * (w1 * in11 - w2 * in01 - Iw1),
                    },
                    .cz = .{
                        .x = in02 + h * (w2 * in22 - w3 * in12 - Iw2),
                        .y = in12 + h * (w3 * in02 - w1 * in22 + Iw1),
                        .z = in22 + h * (w1 * in12 - w2 * in02),
                    },
                };

                omega2 = c.b3Sub(omega2, c.b3Solve3(J, b));
            }

            w = c.b3RotateVector(q, omega2);
        }

        state.linearVelocity = v;
        state.angularVelocity = w;
    }
}

fn integratePositionsTask(block: SolverBlock, context: *StepContext) void {
    validate(block.startIndex + block.count <= c.b3GetSolverSet(context.world, c.b3_awakeSet).*.bodyStates.count);

    const states: [*]c.b3BodyState = context.states;
    const h = context.h;
    const maxLinearSpeed = context.maxLinearVelocity;
    const maxAngularSpeed = c.B3_MAX_ROTATION * context.inv_dt;
    const maxLinearSpeedSquared = maxLinearSpeed * maxLinearSpeed;
    const maxAngularSpeedSquared = maxAngularSpeed * maxAngularSpeed;

    const start: usize = @intCast(block.startIndex);
    for (states[start .. start + block.count]) |*state| {
        var v = state.linearVelocity;
        var w = state.angularVelocity;

        // Clamp to max linear speed
        if (c.b3Dot(v, v) > maxLinearSpeedSquared) {
            const ratio = maxLinearSpeed / c.b3Length(v);
            v = c.b3MulSV(ratio, v);
            state.flags |= c.b3_isSpeedCapped;
        }

        // Clamp to max angular speed
        if (c.b3Dot(w, w) > maxAngularSpeedSquared and (state.flags & c.b3_allowFastRotation) == 0) {
            const ratio = maxAngularSpeed / c.b3Length(w);
            w = c.b3MulSV(ratio, w);
            state.flags |= c.b3_isSpeedCapped;
        }

        state.linearVelocity = v;
        state.angularVelocity = w;
        state.deltaPosition = c.b3MulAdd(state.deltaPosition, h, v);
        state.deltaRotation = c.b3IntegrateRotation(state.deltaRotation, c.b3MulSV(h, w));
    }
}

fn prepareJointsTask(block: SolverBlock, context: *StepContext) void {
    const spans = &context.jointPrepareSpans;

    var index = block.startIndex;
    const endIndex = block.startIndex + block.count;

    // Find color for start index. Linear search but fast.
    var colorIndex: usize = 0;
    while (spans[colorIndex + 1].start <= index) {
        colorIndex += 1;
    }

    // Loop over block
    while (index < endIndex) {
        const colorStart = spans[colorIndex].start;
        const colorEndIndex = c.b3MinInt(spans[colorIndex + 1].start, endIndex);
        const joints = spans[colorIndex].joints; // NULL for a color without joints

        // Loop over color
        while (index < colorEndIndex) : (index += 1) {
            base.assert(0 <= index - colorStart and index - colorStart < spans[colorIndex].count);
            const joint = joints + @as(usize, @intCast(index - colorStart));
            c.b3PrepareJoint(joint, context);
        }

        // Advance to next color
        colorIndex += 1;
    }
}

fn warmStartJointsTask(block: SolverBlock, context: *StepContext) void {
    const color = &context.graph.*.colors[block.colorIndex];
    const joints: [*]c.b3JointSim = color.jointSims.data;

    const start: usize = @intCast(block.startIndex);
    for (joints[start .. start + block.count]) |*joint| {
        c.b3WarmStartJoint(joint, context);
    }
}

fn solveJointsTask(block: SolverBlock, context: *StepContext, useBias: bool, workerIndex: c_int) void {
    const color = &context.graph.*.colors[block.colorIndex];
    const joints: [*]c.b3JointSim = color.jointSims.data;

    base.assert(0 <= block.startIndex and block.startIndex + block.count <= color.jointSims.count);

    const taskContexts: [*]c.b3TaskContext = context.world.*.taskContexts.data;
    const jointStateBitSet = &taskContexts[@intCast(workerIndex)].jointStateBitSet;

    const start: usize = @intCast(block.startIndex);
    for (joints[start .. start + block.count]) |*joint| {
        c.b3SolveJoint(joint, context, useBias);

        if (useBias and (joint.forceThreshold < flt_max or joint.torqueThreshold < flt_max) and
            c.b3GetBit(jointStateBitSet, @bitCast(joint.jointId)) == false)
        {
            var force: f32 = undefined;
            var torque: f32 = undefined;
            c.b3GetJointReaction(context.world, joint, context.inv_h, &force, &torque);

            // Check thresholds. A zero threshold means all awake joints get reported.
            if (force >= joint.forceThreshold or torque >= joint.torqueThreshold) {
                // Flag this joint for processing.
                c.b3SetBit(jointStateBitSet, @bitCast(joint.jointId));
            }
        }
    }
}

const max_continuous_sensor_hits = 8; // B2_MAX_CONTINUOUS_SENSOR_HITS

const ContinuousContext = struct {
    world: *World,
    fastBodySim: *c.b3BodySim,
    fastShape: *c.b3Shape,
    centroid1: Vec3,
    centroid2: Vec3,
    sweep: c.b3Sweep,
    // World base for re-centering sweeps. Keeps TOI in float precision far from the origin.
    base: c.b3Pos,
    fraction: f32,
    sensorHits: [max_continuous_sensor_hits]c.b3SensorHit,
    sensorFractions: [max_continuous_sensor_hits]f32,
    sensorCount: c_int,

    distanceIterations: c_int,
    pushBackIterations: c_int,
    rootIterations: c_int,
};

// This is called from b3DynamicTree_Query for continuous collision
fn continuousQueryCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const shapeId: c_int = @bitCast(@as(u32, @truncate(userData)));
    const continuousContext: *ContinuousContext = @ptrCast(@alignCast(context.?));

    const fastShape = continuousContext.fastShape;
    const fastBodySim = continuousContext.fastBodySim;

    base.assert(fastShape.sensorIndex == c.B3_NULL_INDEX);

    // Skip same shape
    if (shapeId == fastShape.id) {
        return true;
    }

    const world = continuousContext.world;
    const shape = array.get(&world.shapes, shapeId);

    // Skip same body
    if (shape.bodyId == fastShape.bodyId) {
        return true;
    }

    // Skip sensors unless both shapes want sensor events
    const isSensor = shape.sensorIndex != c.B3_NULL_INDEX;
    if (isSensor and ((shape.flags & c.b3_enableSensorEvents) == 0 or (fastShape.flags & c.b3_enableSensorEvents) == 0)) {
        return true;
    }

    // Skip filtered shapes
    var canCollide = c.b3ShouldShapesCollide(fastShape.filter, shape.filter);
    if (canCollide == false) {
        return true;
    }

    const body = array.get(&world.bodies, shape.bodyId);

    const bodySim = c.b3GetBodySim(world, body);
    base.assert(body.type == c.b3_staticBody or (fastBodySim.flags & c.b3_isBullet) != 0);

    // Skip bullets
    if ((body.flags & c.b3_isBullet) != 0) {
        return true;
    }

    // Skip filtered bodies
    const fastBody = array.get(&world.bodies, fastBodySim.bodyId);
    canCollide = c.b3ShouldBodiesCollide(world, fastBody, body);
    if (canCollide == false) {
        return true;
    }

    // Custom user filtering
    if ((shape.flags & c.b3_enableCustomFiltering) != 0 or (fastShape.flags & c.b3_enableCustomFiltering) != 0) {
        if (world.customFilterFcn) |customFilterFcn| {
            const idA: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = world.worldId, .generation = shape.generation };
            const idB: c.b3ShapeId = .{ .index1 = fastShape.id + 1, .world0 = world.worldId, .generation = fastShape.generation };
            canCollide = customFilterFcn(idA, idB, world.customFilterContext);
            if (canCollide == false) {
                return true;
            }
        }
    }

    // todo does having a sweep on shapeA help with bullets?
    var sweepA = c.b3MakeRelativeSweep(bodySim, continuousContext.base);

    // Time of impact versus shape. Supports all shape types
    const output = c.b3ShapeTimeOfImpact(shape, fastShape, &sweepA, &continuousContext.sweep, continuousContext.fraction);
    if (isSensor) {
        // Only accept a sensor hit that is sooner than the current solid hit.
        if (output.fraction <= continuousContext.fraction and continuousContext.sensorCount < max_continuous_sensor_hits) {
            const index: usize = @intCast(continuousContext.sensorCount);

            // The hit shape is a sensor
            const sensorHit: c.b3SensorHit = .{
                .sensorId = shape.id,
                .visitorId = fastShape.id,
            };

            continuousContext.sensorHits[index] = sensorHit;
            continuousContext.sensorFractions[index] = output.fraction;
            continuousContext.sensorCount += 1;
        }
    } else if (0.0 < output.fraction and output.fraction < continuousContext.fraction) {
        var didHit = true;

        if (didHit and ((shape.flags & c.b3_enablePreSolveEvents) != 0 or (fastShape.flags & c.b3_enablePreSolveEvents) != 0)) {
            const shapeIdA: c.b3ShapeId = .{ .index1 = shape.id + 1, .world0 = world.worldId, .generation = shape.generation };
            const shapeIdB: c.b3ShapeId = .{ .index1 = fastShape.id + 1, .world0 = world.worldId, .generation = fastShape.generation };
            const point = c.b3OffsetPos(continuousContext.base, output.point);
            didHit = world.preSolveFcn.?(shapeIdA, shapeIdB, point, output.normal, world.preSolveContext);
        }

        if (didHit) {
            continuousContext.fraction = output.fraction;
            continuousContext.distanceIterations = c.b3MaxInt(continuousContext.distanceIterations, output.distanceIterations);
            continuousContext.pushBackIterations = c.b3MaxInt(continuousContext.pushBackIterations, output.pushBackIterations);
            continuousContext.rootIterations = c.b3MaxInt(continuousContext.rootIterations, output.rootIterations);
        }
    }

    // Continue query
    return true;
}

fn isShapeFast(shape: *const c.b3Shape, centroid1: Vec3, centroid2: Vec3, rotationChord: f32, safetyFactor: f32) bool {
    var radius: f32 = undefined;
    switch (shape.type) {
        c.b3_sphereShape => radius = shape.unnamed_0.sphere.radius,

        c.b3_capsuleShape => radius = 0.5 * c.b3Distance(shape.unnamed_0.capsule.center1, shape.unnamed_0.capsule.center2) + shape.unnamed_0.capsule.radius,

        c.b3_hullShape => {
            const farthestPoint = c.b3FarthestPointOnAABB(shape.unnamed_0.hull.*.aabb, shape.localCentroid);
            radius = c.b3Distance(farthestPoint, shape.localCentroid);
        },

        else => return true,
    }

    const minExtent = c.b3ComputeShapeMinExtent(shape, shape.localCentroid);
    const maxMotion = c.b3Distance(centroid1, centroid2) + rotationChord * radius;
    return maxMotion > safetyFactor * minExtent;
}

// Continuous collision of dynamic versus static
fn solveContinuous(world: *World, bodySimIndex: c_int, taskContext: *c.b3TaskContext, dt: f32) void {
    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    const fastBodySim = array.get(&awakeSet.*.bodySims, bodySimIndex);
    validate((fastBodySim.flags & c.b3_isFast) != 0);

    // Re-center the sweep on the fast body so the TOI and the swept query stay in float precision
    const sweepBase = fastBodySim.center0;

    const sweep = c.b3MakeRelativeSweep(fastBodySim, sweepBase);

    var xf1: c.b3Transform = undefined;
    xf1.q = sweep.q1;
    xf1.p = c.b3Sub(sweep.c1, c.b3RotateVector(sweep.q1, sweep.localCenter));

    var xf2: c.b3Transform = undefined;
    xf2.q = sweep.q2;
    xf2.p = c.b3Sub(sweep.c2, c.b3RotateVector(sweep.q2, sweep.localCenter));

    const staticTree = &world.broadPhase.trees[c.b3_staticBody];
    const kinematicTree = &world.broadPhase.trees[c.b3_kinematicBody];
    const dynamicTree = &world.broadPhase.trees[c.b3_dynamicBody];
    const fastBody = array.get(&world.bodies, fastBodySim.bodyId);

    // The C zero-initializes; the shape and centroids are set per shape before any query, and
    // the sensor arrays are read only below sensorCount.
    var context: ContinuousContext = .{
        .world = world,
        .fastBodySim = fastBodySim,
        .fastShape = undefined,
        .centroid1 = c.b3Vec3_zero,
        .centroid2 = c.b3Vec3_zero,
        .sweep = sweep,
        .base = sweepBase,
        .fraction = 1.0,
        .sensorHits = undefined,
        .sensorFractions = undefined,
        .sensorCount = 0,
        .distanceIterations = 0,
        .pushBackIterations = 0,
        .rootIterations = 0,
    };

    const isBullet = (fastBodySim.flags & c.b3_isBullet) != 0;
    const safetyFactor = fastBody.safetyFactor;
    const rotationChord = 2.0 * c.b3Length(c.b3InvMulQuat(sweep.q1, sweep.q2).v);

    const fatAABBs = world.fatAABBs.data;

    var shapeId = fastBody.headShapeId;
    while (shapeId != c.B3_NULL_INDEX) {
        const fastShape = array.get(&world.shapes, shapeId);
        shapeId = fastShape.nextShapeId;

        context.fastShape = fastShape;
        context.centroid1 = c.b3TransformPoint(xf1, fastShape.localCentroid);
        context.centroid2 = c.b3TransformPoint(xf2, fastShape.localCentroid);

        const box1 = fastShape.aabb;
        // xf2 is relative to the base, so translate the box back to world space, rounding outward
        const box2 = c.b3OffsetAABB(c.b3ComputeShapeAABB(fastShape, xf2), sweepBase);

        // Store this to avoid double computation in the case there is no impact event
        fastShape.aabb = box2;

        // No continuous collision for meshes
        if (fastShape.type == c.b3_meshShape or fastShape.type == c.b3_heightShape) {
            continue;
        }

        // No continuous collision for sensors
        if (fastShape.sensorIndex != c.B3_NULL_INDEX) {
            continue;
        }

        if (isBullet == false) {
            const isFast = isShapeFast(fastShape, context.centroid1, context.centroid2, rotationChord, safetyFactor);
            if (isFast == false) {
                continue;
            }
        }

        const sweptBox = c.b3AABB_Union(box1, box2);
        _ = c.b3DynamicTree_Query(staticTree, sweptBox, std.math.maxInt(u64), false, continuousQueryCallback, &context);

        if (isBullet) {
            _ = c.b3DynamicTree_Query(kinematicTree, sweptBox, std.math.maxInt(u64), false, continuousQueryCallback, &context);
            _ = c.b3DynamicTree_Query(dynamicTree, sweptBox, std.math.maxInt(u64), false, continuousQueryCallback, &context);
        }
    }

    const speculativeScalar = speculativeDistance();

    if (context.fraction < 1.0) {
        // Handle time of impact event. The sweep is relative to the base, so re-add the base
        // to return the advanced pose to world space.
        const q = c.b3NLerp(sweep.q1, sweep.q2, context.fraction);
        const cv = c.b3Lerp(sweep.c1, sweep.c2, context.fraction);
        const origin = c.b3Sub(cv, c.b3RotateVector(q, sweep.localCenter));

        // Advance body
        const transform: c.b3WorldTransform = .{ .p = c.b3OffsetPos(sweepBase, origin), .q = q };
        const center = c.b3OffsetPos(sweepBase, cv);
        fastBodySim.transform = transform;
        fastBodySim.center = center;
        fastBodySim.rotation0 = q;
        fastBodySim.center0 = center;
        fastBodySim.flags |= c.b3_hadTimeOfImpact;

        // Timeloss means there is a lost gravity contribution. Other forces and torques are ignored for now.
        const fastBodyState = array.get(&awakeSet.*.bodyStates, bodySimIndex);
        const v = fastBodyState.linearVelocity;
        const timeLoss = (1.0 - context.fraction) * dt;
        const dv = c.b3MulSV(-timeLoss * fastBodySim.gravityScale, world.gravity);
        fastBodyState.linearVelocity = c.b3Add(v, dv);

        // The move event was written before CCD, so correct it with the impact pose
        const event = array.get(&world.bodyMoveEvents, bodySimIndex);
        event.transform = fastBodySim.transform;

        // Prepare AABBs for broad-phase.
        // Even though a body is fast, it may not move much. So the AABB may not need enlargement.

        shapeId = fastBody.headShapeId;
        while (shapeId != c.B3_NULL_INDEX) {
            const shape = array.get(&world.shapes, shapeId);

            // Must recompute aabb at the interpolated transform
            const aabb = c.b3ComputeFatShapeAABB(shape, transform, speculativeScalar);
            shape.aabb = aabb;

            const shapeFatAABB: *AABB = fatAABBs + @as(usize, @intCast(shapeId));
            if (c.b3AABB_Contains(shapeFatAABB.*, aabb) == false) {
                shapeFatAABB.* = c.b3AABB_Inflate(aabb, shape.aabbMargin);

                // Regular bodies mark the hierarchy as moved using atomic operations.
                // Bullets are handled separately at a later stage.
                if (isBullet == false) {
                    c.b3BroadPhase_MarkProxyMoved(&world.broadPhase, shape.proxyKey, shapeFatAABB.*);
                } else {
                    fastBodySim.flags |= c.b3_enlargeBulletBounds;
                }
            }

            shapeId = shape.nextShapeId;
        }
    } else {
        // No time of impact event

        // Advance body
        fastBodySim.rotation0 = fastBodySim.transform.q;
        fastBodySim.center0 = fastBodySim.center;

        // Prepare AABBs for broad-phase
        shapeId = fastBody.headShapeId;
        while (shapeId != c.B3_NULL_INDEX) {
            const shape = array.get(&world.shapes, shapeId);

            // shape->aabb is still valid from above

            const shapeFatAABB: *AABB = fatAABBs + @as(usize, @intCast(shapeId));
            if (c.b3AABB_Contains(shapeFatAABB.*, shape.aabb) == false) {
                shapeFatAABB.* = c.b3AABB_Inflate(shape.aabb, shape.aabbMargin);

                if (isBullet == false) {
                    c.b3BroadPhase_MarkProxyMoved(&world.broadPhase, shape.proxyKey, shapeFatAABB.*);
                } else {
                    fastBodySim.flags |= c.b3_enlargeBulletBounds;
                }
            }

            shapeId = shape.nextShapeId;
        }
    }

    // Push sensor hits on the the task context for serial processing.
    for (0..@intCast(context.sensorCount)) |i| {
        // Skip any sensor hits that occurred after a solid hit
        if (context.sensorFractions[i] < context.fraction) {
            array.push(&taskContext.sensorHits, context.sensorHits[i]);
        }
    }

    taskContext.distanceIterations = c.b3MaxInt(taskContext.distanceIterations, context.distanceIterations);
    taskContext.pushBackIterations = c.b3MaxInt(taskContext.pushBackIterations, context.pushBackIterations);
    taskContext.rootIterations = c.b3MaxInt(taskContext.rootIterations, context.rootIterations);
}

// Implements b3ParallelForCallback
fn finalizeBodiesTask(startIndex: c_int, endIndex: c_int, workerIndex: c_int, context: ?*anyopaque) callconv(.c) void {
    const stepContext: *StepContext = @ptrCast(@alignCast(context.?));
    const world: *World = stepContext.world;
    const bodies: [*]c.b3Body = world.bodies.data;
    const sims: [*]c.b3BodySim = stepContext.sims;
    const states: [*]c.b3BodyState = stepContext.states;

    base.assert(endIndex <= world.bodyMoveEvents.count);

    const enableSleep = world.enableSleep;
    const enableContinuous = world.enableContinuous;
    const timeStep = stepContext.dt;
    const invTimeStep = stepContext.inv_dt;
    const worldId = world.worldId;

    // The body move event array has should already have the correct size
    const moveEvents: [*]c.b3BodyMoveEvent = world.bodyMoveEvents.data;

    const taskContexts: [*]c.b3TaskContext = world.taskContexts.data;
    const taskContext = &taskContexts[@intCast(workerIndex)];
    const awakeIslandBitSet = &taskContext.awakeIslandBitSet;

    const fatAABBs = world.fatAABBs.data;

    const speculativeScalar = speculativeDistance();

    var simIndex = startIndex;
    while (simIndex < endIndex) : (simIndex += 1) {
        const state = &states[@intCast(simIndex)];
        const sim = &sims[@intCast(simIndex)];

        const v = state.linearVelocity;
        const w = state.angularVelocity;
        const localOmega = c.b3InvRotateVector(sim.transform.q, w);
        const localDeltaRotation = c.b3InvRotateVector(sim.transform.q, state.deltaRotation.v);

        if (c.b3IsValidVec3(v) == false or c.b3IsValidVec3(w) == false) {
            const name = c.b3FindNameWithDefault(&world.names, bodies[@intCast(sim.bodyId)].nameId, "NULL");
            c.b3Log("unstable: %s", name);
        }

        base.assert(c.b3IsValidVec3(v));
        base.assert(c.b3IsValidVec3(w));

        sim.center = c.b3OffsetPos(sim.center, state.deltaPosition);
        sim.transform.q = c.b3NormalizeQuat(c.b3MulQuat(state.deltaRotation, sim.transform.q));

        // Use the velocity of the farthest point on the body to account for rotation.
        const velocityArc = c.b3ModifiedCross(c.b3Abs(localOmega), sim.maxExtent);
        const maxVelocity = c.b3Length(v) + c.b3Length(velocityArc);

        // Sleep needs to observe position correction as well as true velocity.
        // q = [sin(theta/2) * v, cos(theta/2)]
        // for small angles abs(theta) ~= 2 * length(sin(theta/2) * v)
        const rotationArc = c.b3ModifiedCross(c.b3Abs(localDeltaRotation), sim.maxExtent);
        const maxDeltaPosition = c.b3Length(state.deltaPosition) + 2.0 * c.b3Length(rotationArc);

        // Position correction is not as important for sleep as true velocity.
        const positionSleepFactor: f32 = 0.5;
        const sleepVelocity = c.b3MaxFloat(maxVelocity, positionSleepFactor * invTimeStep * maxDeltaPosition);

        // reset state deltas
        state.deltaPosition = c.b3Vec3_zero;
        state.deltaRotation = c.b3Quat_identity;

        sim.transform.p = c.b3OffsetPos(sim.center, c.b3Neg(c.b3RotateVector(sim.transform.q, sim.localCenter)));

        // cache miss here, however I need the shape list below
        const body = &bodies[@intCast(sim.bodyId)];
        body.bodyMoveIndex = simIndex;
        body.sleepVelocity = sleepVelocity;

        const moveEvent = &moveEvents[@intCast(simIndex)];
        moveEvent.userData = body.userData;
        moveEvent.transform = sim.transform;
        moveEvent.bodyId = .{ .index1 = sim.bodyId + 1, .world0 = worldId, .generation = body.generation };
        moveEvent.fellAsleep = false;

        // reset applied force and torque
        sim.force = c.b3Vec3_zero;
        sim.torque = c.b3Vec3_zero;

        // If you hit this then it means you deferred mass computation but never called b3Body_ApplyMassFromShapes
        // or b3Body_SetMassData.
        base.assert((body.flags & c.b3_dirtyMass) == 0);

        // Clear the transient flags (fast, speed capped, had TOI). These flags are conditionally set
        // as part of the code below.
        body.flags &= ~@as(u32, c.b3_bodyTransientFlags);
        sim.flags &= ~@as(u32, c.b3_isFast | c.b3_bodyTransientFlags);

        // The body state flag knows about speed capping (used for debug draw).
        body.flags |= (state.flags & c.b3_isSpeedCapped);
        state.flags &= ~@as(u32, c.b3_bodyTransientFlags);

        if (enableSleep == false or (body.flags & c.b3_enableSleep) == 0 or sleepVelocity > body.sleepThreshold) {
            // Body is not sleepy
            body.sleepTime = 0.0;

            const safetyFactor = body.safetyFactor;
            const maxMotion = c.b3MaxFloat(maxDeltaPosition, maxVelocity * timeStep);
            if (body.type == c.b3_dynamicBody and enableContinuous and maxMotion > safetyFactor * sim.minExtent) {
                // This flag is used for debug draw and contact recycling.
                sim.flags |= c.b3_isFast;

                // Store in fast array for the continuous collision stage
                // This is deterministic because the order of TOI sweeps doesn't matter
                if ((sim.flags & c.b3_isBullet) != 0) {
                    const bulletIndex = atomic.fetchAddInt(&stepContext.bulletBodyCount, 1);
                    stepContext.bulletBodies[@intCast(bulletIndex)] = simIndex;
                } else {
                    solveContinuous(world, simIndex, taskContext, timeStep);
                }
            } else {
                // Body is safe to advance
                sim.center0 = sim.center;
                sim.rotation0 = sim.transform.q;
            }
        } else {
            // Body is safe to advance and is falling asleep
            sim.center0 = sim.center;
            sim.rotation0 = sim.transform.q;
            body.sleepTime += timeStep;
        }

        // Update world space inverse inertia tensor.
        const rotationMatrix = c.b3MakeMatrixFromQuat(sim.transform.q);
        sim.invInertiaWorld = c.b3MulMM(c.b3MulMM(rotationMatrix, sim.invInertiaLocal), c.b3Transpose(rotationMatrix));

        // Any single body in an island can keep it awake
        const island = array.get(&world.islands, body.islandId);
        if (body.sleepTime < c.B3_TIME_TO_SLEEP) {
            // keep island awake
            const islandIndex = island.localIndex;
            c.b3SetBit(awakeIslandBitSet, @bitCast(islandIndex));
        } else if (island.constraintRemoveCount > 0) {
            // Body wants to sleep but its island needs splitting first. Track the sleepiest candidate.
            // Break sleep time ties using the island id to ensure determinism. The cross worker reduction
            // breaks ties the same way.
            if (body.sleepTime > taskContext.splitSleepTime or
                (body.sleepTime == taskContext.splitSleepTime and body.islandId > taskContext.splitIslandId))
            {
                // pick the sleepiest candidate
                taskContext.splitIslandId = body.islandId;
                taskContext.splitSleepTime = body.sleepTime;
            }
        }

        // Update shapes AABBs
        // For fast non-bullet bodies the AABB has already been updated in b3SolveContinuous
        // For fast bullet bodies the AABB will be updated at a later stage
        if ((sim.flags & c.b3_isFast) == 0) {
            const transform = sim.transform;
            var shapeId = body.headShapeId;
            while (shapeId != c.B3_NULL_INDEX) {
                const shape = array.get(&world.shapes, shapeId);

                const aabb = c.b3ComputeFatShapeAABB(shape, transform, speculativeScalar);
                shape.aabb = aabb;

                const shapeFatAABB: *AABB = fatAABBs + @as(usize, @intCast(shapeId));
                if (c.b3AABB_Contains(shapeFatAABB.*, aabb) == false) {
                    shapeFatAABB.* = c.b3AABB_Inflate(aabb, shape.aabbMargin);

                    // Mark the hierarchy as moved using atomic operations.
                    c.b3BroadPhase_MarkProxyMoved(&world.broadPhase, shape.proxyKey, shapeFatAABB.*);
                }

                shapeId = shape.nextShapeId;
            }
        }
    }
}

const BlockDim = struct {
    // number of items per block (except last block)
    size: c_int = 0,

    // total number of blocks
    count: c_int = 0,
};

// A block is a range of tasks, a start index and count as a sub-array. Each worker receives at
// most M blocks of work. The workers may receive less blocks if there is not sufficient work.
// Each block of work has a minimum number of elements (block size). This in turn may limit the
// number of blocks. If there are many elements then the block size is increased so there are
// still at most M blocks of work per worker. M is a tunable number that has two goals:
// 1. keep M small to reduce overhead
// 2. keep M large enough for other workers to be able to steal work
// The block size is a power of two to make math efficient.
fn computeBlockCount(itemCount: c_int, minSize: c_int, maxBlockCount: c_int) BlockDim {
    var dim: BlockDim = .{};
    if (itemCount == 0) {
        return dim;
    }

    if (itemCount <= minSize * maxBlockCount) {
        dim.size = minSize;
    } else {
        dim.size = @divTrunc(itemCount + maxBlockCount - 1, maxBlockCount);
    }

    dim.count = @divTrunc(itemCount + dim.size - 1, dim.size);

    base.assert(dim.count >= 1);
    base.assert(dim.size * dim.count >= itemCount);

    return dim;
}

// Initialize solver blocks for a contiguous range of items. Computes block size internally
// from the same parameters used by computeBlockCount. The atomic claim counter is zeroed
// so workers can CAS (0, 1) on the first stage that owns these blocks.
fn initBlocks(blocks: [*]SyncBlock, dim: BlockDim, itemCount: c_int, blockType: u8, colorIndex: u8) void {
    if (dim.count == 0) {
        return;
    }

    base.assert(itemCount >= dim.count);

    // Compute the number of elements per block
    const blockSize = dim.size;

    // Simulation too big
    base.assert(blockSize <= std.math.maxInt(u16));

    const count: usize = @intCast(dim.count);
    for (blocks[0..count], 0..) |*syncBlock, i| {
        syncBlock.block.startIndex = @as(c_int, @intCast(i)) * blockSize;
        syncBlock.block.count = @truncate(@as(c_uint, @bitCast(blockSize)));
        syncBlock.block.blockType = blockType;
        syncBlock.block.colorIndex = colorIndex;
        atomic.storeInt(&syncBlock.syncIndex, 0);
    }

    // The last block may not be full
    blocks[count - 1].block.count = @truncate(@as(c_uint, @bitCast(itemCount - (dim.count - 1) * blockSize)));

    validate(blocks[count - 1].block.count <= blockSize);
    validate((dim.count - 1) * dim.size + blocks[count - 1].block.count == itemCount);
}

inline fn initStage(stage: [*]SolverStage, @"type": c.b3SolverStageType, blocks: [*c]SyncBlock, blockCount: c_int, colorIndex: u8) [*]SolverStage {
    stage[0].type = @"type";
    stage[0].blocks = blocks;
    stage[0].blockCount = blockCount;
    stage[0].colorIndex = colorIndex;
    atomic.storeInt(&stage[0].completionCount, 0);
    return stage + 1;
}

// Initialize one stage per color for each iteration. Used for warm start, solve, relax, and restitution.
// All iterations of a given color share the same b3SyncBlock array so the per-block syncIndex
// grows monotonically across stages within that color.
fn initColorStages(firstStage: [*]SolverStage, @"type": c.b3SolverStageType, iterationCount: c_int, activeColorCount: usize, colorBlocks: [*]const [*c]SyncBlock, colorBlockCounts: [*]const c_int, activeColorIndices: [*]const c_int) [*]SolverStage {
    var stage = firstStage;
    for (0..@intCast(iterationCount)) |_| {
        for (0..activeColorCount) |i| {
            stage = initStage(stage, @"type", colorBlocks[i], colorBlockCounts[i], @intCast(activeColorIndices[i]));
        }
    }
    return stage;
}

fn executeBlock(stage: *SolverStage, context: *StepContext, block: SolverBlock, workerIndex: c_int) void {
    const stageType = stage.type;
    const blockType = block.blockType;

    switch (stageType) {
        c.b3_stagePrepareJoints => prepareJointsTask(block, context),

        c.b3_stagePrepareWideContacts => c.b3PrepareContacts_Convex(block, context),

        c.b3_stagePrepareContacts => c.b3PrepareContacts_MeshWide(block, context),

        c.b3_stageIntegrateVelocities => integrateVelocitiesTask(block, context),

        c.b3_stageWarmStart => {
            if (blockType == c.b3_graphJointBlock) {
                warmStartJointsTask(block, context);
            } else if (blockType == c.b3_graphWideContactBlock) {
                c.b3WarmStartContacts_Convex(block, context);
            } else {
                c.b3WarmStartContacts_MeshWide(block, context);
            }
        },

        c.b3_stageSolve => {
            if (blockType == c.b3_graphJointBlock) {
                const useBias = true;
                solveJointsTask(block, context, useBias, workerIndex);
            } else if (blockType == c.b3_graphWideContactBlock) {
                c.b3PushContacts_Convex(block, context);
            } else {
                c.b3PushContacts_MeshWide(block, context);
            }
        },

        c.b3_stageIntegratePositions => integratePositionsTask(block, context),

        c.b3_stageRelax => {
            if (blockType == c.b3_graphJointBlock) {
                const useBias = false;
                solveJointsTask(block, context, useBias, workerIndex);
            } else if (blockType == c.b3_graphWideContactBlock) {
                c.b3SolveContacts_Convex(block, context);
            } else {
                c.b3SolveContacts_MeshWide(block, context);
            }
        },

        c.b3_stageRestitution => {
            if (blockType == c.b3_graphWideContactBlock) {
                c.b3ApplyRestitution_Convex(block, context);
            } else if (blockType == c.b3_graphContactBlock) {
                c.b3ApplyRestitution_MeshWide(block, context);
            }
        },

        c.b3_stageStoreWideImpulses => c.b3StoreImpulses_Convex(block, context, workerIndex),

        c.b3_stageStoreImpulses => c.b3StoreImpulses_MeshWide(block, context, workerIndex),

        else => {},
    }
}

// This staggers the worker start indices so they avoid touching the same solver blocks
inline fn getWorkerStartIndex(workerIndex: c_int, blockCount: c_int, workerCount: c_int) c_int {
    if (blockCount <= workerCount) {
        return if (workerIndex < blockCount) workerIndex else c.B3_NULL_INDEX;
    }

    const blocksPerWorker = @divTrunc(blockCount, workerCount);
    const remainder = blockCount - blocksPerWorker * workerCount;
    return blocksPerWorker * workerIndex + c.b3MinInt(remainder, workerIndex);
}

// Execute a stage, which is an array of solver blocks, each controlled with an atomic sync index.
// Each worker starts at its home index and sweeps the ring, CAS-claiming any unclaimed blocks.
fn executeStage(stage: *SolverStage, context: *StepContext, previousSyncIndex: c_int, syncIndex: c_int, workerIndex: c_int) void {
    var completedCount: c_int = 0;
    const blocks: [*]SyncBlock = stage.blocks;
    const blockCount = stage.blockCount;

    var startIndex = getWorkerStartIndex(workerIndex, blockCount, context.workerCount);
    if (startIndex == c.B3_NULL_INDEX) {
        if (workerIndex != context.orchestratorIndex) {
            return;
        }

        startIndex = 0;
    }

    base.assert(0 <= startIndex and startIndex < blockCount);

    var blockIndex = startIndex;
    for (0..@intCast(blockCount)) |_| {
        if (atomic.compareExchangeInt(&blocks[@intCast(blockIndex)].syncIndex, previousSyncIndex, syncIndex)) {
            base.assert(completedCount < blockCount);

            // Pass the descriptor by value -- the wrapping b3SyncBlock holds the atomic
            // syncIndex but we only copy .block, so the struct copy never aliases the CAS target.
            executeBlock(stage, context, blocks[@intCast(blockIndex)].block, workerIndex);
            completedCount += 1;
        }

        blockIndex += 1;
        if (blockIndex >= blockCount) {
            blockIndex = 0;
        }
    }

    _ = atomic.fetchAddInt(&stage.completionCount, completedCount);
}

// Execute a stage on the orchestrator, whichever solver task claimed that role.
fn executeMainStage(stage: *SolverStage, context: *StepContext, syncBits: u32) void {
    const blockCount = stage.blockCount;
    if (blockCount == 0) {
        return;
    }

    const workerIndex = context.orchestratorIndex;

    if (blockCount == 1) {
        executeBlock(stage, context, stage.blocks[0].block, workerIndex);
    } else {
        atomic.storeU32(&context.atomicSyncBits, syncBits);

        const syncIndex: c_int = @intCast((syncBits >> 16) & 0xFFFF);
        base.assert(syncIndex > 0);
        const previousSyncIndex = syncIndex - 1;

        executeStage(stage, context, previousSyncIndex, syncIndex, workerIndex);

        // Spin waiting for thieves to finish
        while (atomic.loadInt(&stage.completionCount) != blockCount) {
            b3Pause();
        }

        atomic.storeInt(&stage.completionCount, 0);
    }
}

/// ( index << 16 ) | stageIndex, as the C's int/uint32_t arithmetic gives for these small values.
inline fn makeSyncBits(syncIndex: anytype, stageIndex: c_int) u32 {
    return (@as(u32, @intCast(syncIndex)) << 16) | @as(u32, @intCast(stageIndex));
}

// Parallel solver task
fn solverTask(taskContext: ?*anyopaque) callconv(.c) void {
    const workerContext: *c.b3WorkerContext = @ptrCast(@alignCast(taskContext.?));
    const workerIndex = workerContext.workerIndex;
    const context: *StepContext = workerContext.context;
    const activeColorCount = context.activeColorCount;
    const stages: [*]SolverStage = context.stages;
    const profile = &context.world.*.profile;

    if (atomic.compareExchangeInt(&context.orchestratorClaimed, 0, 1)) {
        context.orchestratorIndex = workerIndex;

        // The orchestrator synchronizes the workers and does work itself.
        //
        // This needs to be a task for the main thread because the user's task system may execute
        // the tasks serially and this is the first task. This single task is able to fully
        // complete all work even if all other workers are blocked.

        // Stages are re-used by loops so that I don't need more stages for large substep counts.
        // The sync indices grow monotonically for the body/graph/constraint groupings because they share solver blocks.
        // The stage index and sync indices are combined in to sync bits for atomic synchronization.
        // The workers need to compute the previous sync index for a given stage so that CAS works correctly. This
        // setup makes this easy to do.

        var ticks = c.b3GetTicks();

        var bodySyncIndex: c_int = 1;
        var stageIndex: c_int = 0;

        // Prepare joint constraints
        var jointSyncIndex: u32 = 1;
        var syncBits = makeSyncBits(jointSyncIndex, stageIndex);
        base.assert(stages[@intCast(stageIndex)].type == c.b3_stagePrepareJoints);
        executeMainStage(&stages[@intCast(stageIndex)], context, syncBits);
        stageIndex += 1;
        jointSyncIndex += 1;

        // Prepare convex contact constraints
        var convexSyncIndex: u32 = 1;
        syncBits = makeSyncBits(convexSyncIndex, stageIndex);
        base.assert(stages[@intCast(stageIndex)].type == c.b3_stagePrepareWideContacts);
        executeMainStage(&stages[@intCast(stageIndex)], context, syncBits);
        stageIndex += 1;
        convexSyncIndex += 1;

        // Prepare mesh contact constraints
        var meshSyncIndex: u32 = 1;
        syncBits = makeSyncBits(meshSyncIndex, stageIndex);
        base.assert(stages[@intCast(stageIndex)].type == c.b3_stagePrepareContacts);
        executeMainStage(&stages[@intCast(stageIndex)], context, syncBits);
        stageIndex += 1;
        meshSyncIndex += 1;

        // Single-threaded overflow work. These constraints don't fit in the graph coloring.
        c.b3PrepareJoints_Overflow(context);
        c.b3PrepareContacts_Overflow(context);

        profile.prepareConstraints += c.b3GetMillisecondsAndReset(&ticks);

        var graphSyncIndex: c_int = 1;
        const subStepCount = context.subStepCount;
        for (0..@intCast(subStepCount)) |_| {
            // stageIndex restarted each iteration
            // syncBits still increases monotonically because the upper bits increase each iteration
            var iterationStageIndex = stageIndex;

            // Integrate velocities
            syncBits = makeSyncBits(bodySyncIndex, iterationStageIndex);
            base.assert(stages[@intCast(iterationStageIndex)].type == c.b3_stageIntegrateVelocities);
            executeMainStage(&stages[@intCast(iterationStageIndex)], context, syncBits);
            iterationStageIndex += 1;
            bodySyncIndex += 1;

            profile.integrateVelocities += c.b3GetMillisecondsAndReset(&ticks);

            // Warm start constraints
            c.b3WarmStartJoints_Overflow(context);
            c.b3WarmStartContacts_Overflow(context);

            for (0..@intCast(activeColorCount)) |_| {
                syncBits = makeSyncBits(graphSyncIndex, iterationStageIndex);
                base.assert(stages[@intCast(iterationStageIndex)].type == c.b3_stageWarmStart);
                executeMainStage(&stages[@intCast(iterationStageIndex)], context, syncBits);
                iterationStageIndex += 1;
            }
            graphSyncIndex += 1;

            profile.warmStart += c.b3GetMillisecondsAndReset(&ticks);

            // Solve constraints
            var useBias = true;
            for (0..iterations) |_| {
                // Overflow constraints have lower priority. Typically these are dynamic-vs-dynamic.
                c.b3SolveJoints_Overflow(context, useBias);
                c.b3PushContacts_Overflow(context);

                for (0..@intCast(activeColorCount)) |_| {
                    syncBits = makeSyncBits(graphSyncIndex, iterationStageIndex);
                    base.assert(stages[@intCast(iterationStageIndex)].type == c.b3_stageSolve);
                    executeMainStage(&stages[@intCast(iterationStageIndex)], context, syncBits);
                    iterationStageIndex += 1;
                }
                graphSyncIndex += 1;
            }

            profile.solveImpulses += c.b3GetMillisecondsAndReset(&ticks);

            // Integrate positions
            base.assert(stages[@intCast(iterationStageIndex)].type == c.b3_stageIntegratePositions);
            syncBits = makeSyncBits(bodySyncIndex, iterationStageIndex);
            executeMainStage(&stages[@intCast(iterationStageIndex)], context, syncBits);
            iterationStageIndex += 1;
            bodySyncIndex += 1;

            profile.integratePositions += c.b3GetMillisecondsAndReset(&ticks);

            // Relax constraints
            useBias = false;
            for (0..relax_iterations) |_| {
                c.b3SolveJoints_Overflow(context, useBias);
                c.b3SolveContacts_Overflow(context);

                for (0..@intCast(activeColorCount)) |_| {
                    syncBits = makeSyncBits(graphSyncIndex, iterationStageIndex);
                    base.assert(stages[@intCast(iterationStageIndex)].type == c.b3_stageRelax);
                    executeMainStage(&stages[@intCast(iterationStageIndex)], context, syncBits);
                    iterationStageIndex += 1;
                }
                graphSyncIndex += 1;
            }

            profile.relaxImpulses += c.b3GetMillisecondsAndReset(&ticks);
        }

        // Advance the stage according to the sub-stepping tasks just completed
        // integrate velocities / warm start / solve / integrate positions / relax
        stageIndex += 1 + activeColorCount + iterations * activeColorCount + 1 + relax_iterations * activeColorCount;

        const restitutionIterations = context.world.*.restitutionIterations;
        if (restitutionIterations > 0 and atomic.loadInt(&context.anyRestitution) != 0) {
            for (0..@intCast(restitutionIterations)) |_| {
                c.b3ApplyRestitution_Overflow(context);

                var iterationStageIndex = stageIndex;
                for (0..@intCast(activeColorCount)) |_| {
                    syncBits = makeSyncBits(graphSyncIndex, iterationStageIndex);
                    base.assert(stages[@intCast(iterationStageIndex)].type == c.b3_stageRestitution);
                    executeMainStage(&stages[@intCast(iterationStageIndex)], context, syncBits);
                    iterationStageIndex += 1;
                }
                graphSyncIndex += 1;
            }

            profile.restitution += c.b3GetMillisecondsAndReset(&ticks);
        }

        stageIndex += activeColorCount;

        // Store impulses
        c.b3StoreImpulses_Overflow(context);

        syncBits = makeSyncBits(convexSyncIndex, stageIndex);
        base.assert(stages[@intCast(stageIndex)].type == c.b3_stageStoreWideImpulses);
        executeMainStage(&stages[@intCast(stageIndex)], context, syncBits);
        stageIndex += 1;

        syncBits = makeSyncBits(meshSyncIndex, stageIndex);
        base.assert(stages[@intCast(stageIndex)].type == c.b3_stageStoreImpulses);
        executeMainStage(&stages[@intCast(stageIndex)], context, syncBits);
        stageIndex += 1;

        profile.storeImpulses += c.b3GetMillisecondsAndReset(&ticks);

        // Signal workers to finish
        atomic.storeU32(&context.atomicSyncBits, std.math.maxInt(u32));

        base.assert(stageIndex == context.stageCount);
        return;
    }

    // Worker spins and waits for work
    var lastSyncBits: u32 = 0;
    while (true) {
        // Spin until main thread bumps changes the sync bits. This can waste significant time overall, but it is necessary for
        // parallel simulation with graph coloring.
        // todo improve this spinner
        var syncBits: u32 = undefined;
        var spinCount: c_int = 0;
        while (true) {
            syncBits = atomic.loadU32(&context.atomicSyncBits);
            if (syncBits != lastSyncBits) break;

            if (spinCount > 5) {
                c.b3Yield();
                spinCount = 0;
            } else {
                // Using the cycle counter helps to account for variation in mm_pause timing across different
                // CPUs. However, this is X64 only.
                b3Pause();
                b3Pause();
                spinCount += 1;
            }
        }

        if (syncBits == std.math.maxInt(u32)) {
            // sentinel hit
            break;
        }

        const stageIndex: c_int = @intCast(syncBits & 0xFFFF);
        base.assert(stageIndex < context.stageCount);

        const syncIndex: c_int = @intCast((syncBits >> 16) & 0xFFFF);
        base.assert(syncIndex > 0);

        const previousSyncIndex = syncIndex - 1;

        const stage = &stages[@intCast(stageIndex)];
        executeStage(stage, context, previousSyncIndex, syncIndex, workerIndex);

        lastSyncBits = syncBits;
    }
}

fn bulletBodyTask(startIndex: c_int, endIndex: c_int, workerIndex: c_int, context: ?*anyopaque) callconv(.c) void {
    const stepContext: *StepContext = @ptrCast(@alignCast(context.?));
    const world: *World = stepContext.world;
    const taskContext = array.get(&world.taskContexts, workerIndex);

    base.assert(startIndex <= endIndex);

    var i = startIndex;
    while (i < endIndex) : (i += 1) {
        const simIndex = stepContext.bulletBodies[@intCast(i)];
        solveContinuous(world, simIndex, taskContext, stepContext.dt);
    }
}

/// ( (uint8_t*)p + offset ): byte offset into a stack allocation.
inline fn byteOffset(p: ?*anyopaque, offset: c_int) ?*anyopaque {
    const bytes: [*c]u8 = @ptrCast(p);
    return bytes + @as(usize, @intCast(offset));
}

// Solve with graph coloring
pub export fn b3BeginSolve(world: *World, stepContext: *StepContext) bool {
    const simdShift: u5 = if (world.simdWidth == 8) 3 else 2;

    // Only count steps that advance the simulation
    world.stepIndex += 1;

    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    const awakeBodyCount = awakeSet.*.bodySims.count;
    if (awakeBodyCount == 0) {
        return false;
    }

    stepContext.awakeBodyCount = awakeBodyCount;

    // Solve constraints using graph coloring
    {
        var setupTicks = c.b3GetTicks();

        // Prepare buffers for continuous collision (fast bodies)
        atomic.storeInt(&stepContext.bulletBodyCount, 0);
        stepContext.bulletBodies = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, awakeBodyCount * @sizeOf(c_int), "bullet bodies")));

        const graph = &world.constraintGraph;
        const colors: [*]c.b3GraphColor = &graph.colors;

        stepContext.sims = awakeSet.*.bodySims.data;
        stepContext.staticSims = c.b3GetSolverSet(world, c.b3_staticSet).*.bodySims.data;
        stepContext.states = awakeSet.*.bodyStates.data;

        // count contacts, joints, and colors
        var activeColorCount: c_int = 0;
        for (colors[0 .. graph_color_count - 1]) |*color| {
            const perColorContactCount = color.convexContacts.count + color.contacts.count;
            const perColorJointCount = color.jointSims.count;
            const occupancyCount = perColorContactCount + perColorJointCount;
            activeColorCount += if (occupancyCount > 0) 1 else 0;
        }

        // prepare for move events
        array.resize(&world.bodyMoveEvents, awakeBodyCount);

        const workerCount = world.workerCount;

        // Target 4 blocks per worker to allow work stealing
        const maxBlockCount = 4 * workerCount;

        // Body blocks are for parallel iteration over bodies directly (integration, update transforms)
        const minBodiesPerBlock = 32;
        const bodyDim = computeBlockCount(awakeBodyCount, minBodiesPerBlock, maxBlockCount);

        const minContactsPerBlock = 4;
        const minJointsPerBlock = 4;

        // Configure blocks for tasks parallel-for each active graph color
        // The blocks are a mix of convex contact, mesh contact, and joint blocks
        var activeColorIndices: [graph_color_count]c_int = undefined;
        var colorWideContactCounts: [graph_color_count]c_int = undefined;
        var colorMeshContactCounts: [graph_color_count]c_int = undefined;
        var colorMeshGroupCounts: [graph_color_count]c_int = undefined;
        var colorJointCounts: [graph_color_count]c_int = undefined;
        var graphWideContactDims: [graph_color_count]BlockDim = undefined;
        var graphMeshContactDims: [graph_color_count]BlockDim = undefined;
        var graphJointDims: [graph_color_count]BlockDim = undefined;
        var graphBlockCount: c_int = 0;

        // ac is the active color index (c in the C)
        var wideContactCount: c_int = 0;
        var meshContactCount: c_int = 0;
        var meshGroupCount: c_int = 0;
        var jointCount: c_int = 0;
        var ac: usize = 0;
        for (colors[0 .. graph_color_count - 1], 0..) |*color, i| {
            const colorConvexContactCount = color.convexContacts.count;
            const colorMeshContactCount = color.contacts.count;
            const colorJointCount = color.jointSims.count;

            if (colorConvexContactCount + colorMeshContactCount + colorJointCount == 0) {
                continue;
            }

            activeColorIndices[ac] = @intCast(i);

            // Ceiling for wide constraint count
            const colorWideConstraintCount: c_int = if (colorConvexContactCount > 0) ((colorConvexContactCount - 1) >> simdShift) + 1 else 0;
            wideContactCount += colorWideConstraintCount;
            colorWideContactCounts[ac] = colorWideConstraintCount;

            colorMeshContactCounts[ac] = colorMeshContactCount;
            meshContactCount += colorMeshContactCount;

            const colorMeshGroupCount: c_int = if (colorMeshContactCount > 0) ((colorMeshContactCount - 1) >> simdShift) + 1 else 0;
            colorMeshGroupCounts[ac] = colorMeshGroupCount;
            meshGroupCount += colorMeshGroupCount;

            colorJointCounts[ac] = colorJointCount;
            jointCount += colorJointCount;

            // Solver block dimensions
            graphWideContactDims[ac] = computeBlockCount(colorWideConstraintCount, minContactsPerBlock, maxBlockCount);
            graphMeshContactDims[ac] = computeBlockCount(colorMeshGroupCount, minContactsPerBlock, maxBlockCount);
            graphJointDims[ac] = computeBlockCount(colorJointCount, minJointsPerBlock, maxBlockCount);
            graphBlockCount += graphWideContactDims[ac].count + graphMeshContactDims[ac].count + graphJointDims[ac].count;

            ac += 1;
        }
        activeColorCount = @intCast(ac);
        const activeColors: usize = ac;

        // Prepare and store run as one flat parallel-for over the entire wide constraint range,
        // partitioned into uniformly sized blocks. Color info is consulted inside the task via
        // a small span array, so blocks do not need to honor color boundaries here.
        const convexPrepareDim = computeBlockCount(wideContactCount, minContactsPerBlock, maxBlockCount);
        const meshPrepareDim = computeBlockCount(meshGroupCount, minContactsPerBlock, maxBlockCount);
        const jointPrepareDim = computeBlockCount(jointCount, minJointsPerBlock, maxBlockCount);

        const wideContactByteCount = c.b3GetWideContactConstraintByteCount(world.simdWidth);
        const wideConstraints = c.b3StackAlloc(&world.stack, wideContactCount * wideContactByteCount, "wide contacts");

        const meshLaneOrder: [*]c_int = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, meshContactCount * @sizeOf(c_int), "mesh lane order")));
        const meshManifoldStarts: [*]c_int = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, (meshGroupCount + 1) * @sizeOf(c_int), "mesh manifold starts")));

        // Sort mesh contacts by manifold count so that contacts with more manifolds are solved
        // together keeping the SIMD lanes fuller and less ragged.
        var meshSlotCount: c_int = 0;
        {
            var maxManifoldCount: c_int = 0;
            for (0..activeColors) |i| {
                const color = &colors[@intCast(activeColorIndices[i])];
                const specs = color.contacts.data; // NULL for a color without mesh contacts
                const colorContactCount: usize = @intCast(colorMeshContactCounts[i]);
                for (0..colorContactCount) |j| {
                    maxManifoldCount = c.b3MaxInt(maxManifoldCount, specs[j].manifoldCount);
                }
            }

            const bucketStarts: [*]c_int = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, (maxManifoldCount + 1) * @sizeOf(c_int), "mesh buckets")));
            const bucketCount: usize = @intCast(maxManifoldCount + 1);

            var orderBase: c_int = 0;
            var groupBase: c_int = 0;
            for (0..activeColors) |i| {
                const color = &colors[@intCast(activeColorIndices[i])];
                const colorContactCount: usize = @intCast(colorMeshContactCounts[i]);
                if (colorContactCount == 0) {
                    continue;
                }

                const specs: [*]const c.b3ContactSpec = color.contacts.data;
                const order = meshLaneOrder + @as(usize, @intCast(orderBase));

                for (bucketStarts[0..bucketCount]) |*bucketStart| {
                    bucketStart.* = 0;
                }

                for (specs[0..colorContactCount]) |spec| {
                    bucketStarts[@intCast(spec.manifoldCount)] += 1;
                }

                var start: c_int = 0;
                var k = bucketCount;
                while (k > 0) {
                    k -= 1;
                    const count = bucketStarts[k];
                    bucketStarts[k] = start;
                    start += count;
                }

                for (specs[0..colorContactCount], 0..) |spec, j| {
                    const slot = &bucketStarts[@intCast(spec.manifoldCount)];
                    order[@intCast(slot.*)] = @intCast(j);
                    slot.* += 1;
                }

                const colorMeshGroupCount = colorMeshGroupCounts[i];
                for (0..@intCast(colorMeshGroupCount)) |g| {
                    const slotCount = specs[@intCast(order[g << simdShift])].manifoldCount;
                    meshManifoldStarts[@as(usize, @intCast(groupBase)) + g] = meshSlotCount;
                    meshSlotCount += slotCount;
                }

                orderBase += @intCast(colorContactCount);
                groupBase += colorMeshGroupCount;
            }

            base.assert(orderBase == meshContactCount);
            base.assert(groupBase == meshGroupCount);
            meshManifoldStarts[@intCast(meshGroupCount)] = meshSlotCount;

            c.b3StackFree(&world.stack, bucketStarts);
        }

        const wideMeshConstraintByteCount = c.b3GetWideMeshConstraintByteCount(world.simdWidth);
        const wideMeshManifoldByteCount = c.b3GetWideMeshManifoldByteCount(world.simdWidth);
        const wideMeshConstraints = c.b3StackAlloc(&world.stack, meshGroupCount * wideMeshConstraintByteCount + meshSlotCount * wideMeshManifoldByteCount, "wide mesh constraints");

        const overflow = &colors[c.B3_OVERFLOW_INDEX];
        const overflowCount = overflow.contacts.count;
        var overflowManifoldCount: c_int = 0;
        for (0..@intCast(overflowCount)) |i| {
            overflow.contacts.data[i].manifoldStart = overflowManifoldCount;
            overflowManifoldCount += overflow.contacts.data[i].manifoldCount;
        }

        overflow.contactConstraints = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, overflowCount * @sizeOf(c.b3ContactConstraint), "overflow contacts")));
        overflow.manifoldConstraints = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, overflowManifoldCount * @sizeOf(c.b3ManifoldConstraint), "overflow manifolds")));

        // Build the span table for the flat prepare/store parallel-for while I slice the
        // wide constraint buffer across colors. One entry per active color plus a sentinel
        // at wideContactCount.
        const widePrepareSpans = &stepContext.widePrepareSpans;
        const meshPrepareSpans = &stepContext.meshPrepareSpans;
        const jointPrepareSpans = &stepContext.jointPrepareSpans;

        // Distribute transient constraints to each graph color and prepare spans
        {
            var wideBase: c_int = 0;
            var contactBase: c_int = 0;
            var meshGroupBase: c_int = 0;
            var jointBase: c_int = 0;
            for (0..activeColors) |i| {
                const j: usize = @intCast(activeColorIndices[i]);
                const color = &colors[j];

                const colorConvexContactCount = color.convexContacts.count;
                widePrepareSpans[i].start = wideBase;
                widePrepareSpans[i].count = colorConvexContactCount;
                widePrepareSpans[i].contacts = color.convexContacts.data;

                if (colorConvexContactCount == 0) {
                    color.wideConstraints = null;
                    color.wideConstraintCount = 0;
                } else {
                    color.wideConstraints = byteOffset(wideConstraints, wideBase * wideContactByteCount);

                    const colorContactCountW = ((colorConvexContactCount - 1) >> simdShift) + 1;
                    color.wideConstraintCount = colorContactCountW;
                    wideBase += colorContactCountW;
                }

                const colorContactCount = color.contacts.count;
                meshPrepareSpans[i].start = meshGroupBase;
                meshPrepareSpans[i].count = colorContactCount;
                meshPrepareSpans[i].contacts = color.contacts.data;
                meshPrepareSpans[i].order = meshLaneOrder + @as(usize, @intCast(contactBase));

                if (colorContactCount == 0) {
                    color.wideMeshConstraints = null;
                    color.wideMeshManifoldStarts = null;
                    color.wideMeshConstraintCount = 0;
                } else {
                    const colorMeshGroupCount = colorMeshGroupCounts[i];
                    color.wideMeshConstraints = byteOffset(wideMeshConstraints, meshGroupBase * wideMeshConstraintByteCount +
                        meshManifoldStarts[@intCast(meshGroupBase)] * wideMeshManifoldByteCount);
                    color.wideMeshManifoldStarts = meshManifoldStarts + @as(usize, @intCast(meshGroupBase));
                    color.wideMeshConstraintCount = colorMeshGroupCount;
                    meshGroupBase += colorMeshGroupCount;
                    contactBase += colorContactCount;
                }

                jointPrepareSpans[i].start = jointBase;
                jointPrepareSpans[i].count = color.jointSims.count;
                jointPrepareSpans[i].joints = color.jointSims.data;
                jointBase += color.jointSims.count;
            }

            // Sentinels
            widePrepareSpans[activeColors].start = wideContactCount;
            widePrepareSpans[activeColors].count = 0;
            widePrepareSpans[activeColors].contacts = null;
            base.assert(wideBase == wideContactCount);

            meshPrepareSpans[activeColors].start = meshGroupCount;
            meshPrepareSpans[activeColors].count = 0;
            meshPrepareSpans[activeColors].contacts = null;
            meshPrepareSpans[activeColors].order = null;
            base.assert(contactBase == meshContactCount);
            base.assert(meshGroupBase == meshGroupCount);

            jointPrepareSpans[activeColors].start = jointCount;
            jointPrepareSpans[activeColors].count = 0;
            jointPrepareSpans[activeColors].joints = null;
            base.assert(jointBase == jointCount);
        }

        var stageCount: c_int = 0;

        // b3_stagePrepareJoints
        stageCount += 1;
        // b3_stagePrepareWideContacts
        stageCount += 1;
        // b3_stagePrepareContacts
        stageCount += 1;
        // b3_stageIntegrateVelocities
        stageCount += 1;
        // b3_stageWarmStart
        stageCount += activeColorCount;
        // b3_stageSolve
        stageCount += iterations * activeColorCount;
        // b3_stageIntegratePositions
        stageCount += 1;
        // b3_stageRelax
        stageCount += relax_iterations * activeColorCount;
        // b3_stageRestitution
        stageCount += activeColorCount;
        // b3_stageStoreWideImpulses
        stageCount += 1;
        // b3_stageStoreImpulses
        stageCount += 1;

        const stages: [*]SolverStage = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, stageCount * @sizeOf(SolverStage), "stages")));
        const bodyBlocks: [*]SyncBlock = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, bodyDim.count * @sizeOf(SyncBlock), "body blocks")));
        const convexBlocks: [*]SyncBlock = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, convexPrepareDim.count * @sizeOf(SyncBlock), "convex blocks")));
        const meshBlocks: [*]SyncBlock = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, meshPrepareDim.count * @sizeOf(SyncBlock), "mesh blocks")));
        const jointBlocks: [*]SyncBlock = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, jointPrepareDim.count * @sizeOf(SyncBlock), "joint blocks")));
        const graphBlocks: [*]SyncBlock = @ptrCast(@alignCast(c.b3StackAlloc(&world.stack, graphBlockCount * @sizeOf(SyncBlock), "graph blocks")));

        const no_color = std.math.maxInt(u8); // UINT8_MAX

        // Prepare body blocks
        initBlocks(bodyBlocks, bodyDim, awakeBodyCount, c.b3_bodyBlock, no_color);

        // Prepare blocks as a single flat parallel-for over the whole constraint range.
        // The task walks spans to decode flat slot indices back to per-color arrays.
        initBlocks(convexBlocks, convexPrepareDim, wideContactCount, c.b3_wideContactBlock, no_color);
        initBlocks(meshBlocks, meshPrepareDim, meshGroupCount, c.b3_contactBlock, no_color);
        initBlocks(jointBlocks, jointPrepareDim, jointCount, c.b3_jointBlock, no_color);

        // Prepare graph work blocks. Each color gets joint blocks followed by contact blocks.
        var graphColorBlocks: [graph_color_count][*c]SyncBlock = @splat(null);
        var baseGraphBlock = graphBlocks;
        var graphBlockCounts: [graph_color_count]c_int = @splat(0);
        for (0..activeColors) |i| {
            graphColorBlocks[i] = baseGraphBlock;

            const colorIndex: u8 = @intCast(activeColorIndices[i]);
            initBlocks(baseGraphBlock, graphJointDims[i], colorJointCounts[i], c.b3_graphJointBlock, colorIndex);
            baseGraphBlock += @as(usize, @intCast(graphJointDims[i].count));

            initBlocks(baseGraphBlock, graphWideContactDims[i], colorWideContactCounts[i], c.b3_graphWideContactBlock, colorIndex);
            baseGraphBlock += @as(usize, @intCast(graphWideContactDims[i].count));

            initBlocks(baseGraphBlock, graphMeshContactDims[i], colorMeshGroupCounts[i], c.b3_graphContactBlock, colorIndex);
            baseGraphBlock += @as(usize, @intCast(graphMeshContactDims[i].count));

            graphBlockCounts[i] = graphJointDims[i].count + graphWideContactDims[i].count + graphMeshContactDims[i].count;
        }

        base.assert((@intFromPtr(baseGraphBlock) - @intFromPtr(graphBlocks)) / @sizeOf(SyncBlock) == @as(usize, @intCast(graphBlockCount)));

        var stage = stages;
        stage = initStage(stage, c.b3_stagePrepareJoints, jointBlocks, jointPrepareDim.count, no_color);
        stage = initStage(stage, c.b3_stagePrepareWideContacts, convexBlocks, convexPrepareDim.count, no_color);
        stage = initStage(stage, c.b3_stagePrepareContacts, meshBlocks, meshPrepareDim.count, no_color);
        stage = initStage(stage, c.b3_stageIntegrateVelocities, bodyBlocks, bodyDim.count, no_color);
        stage = initColorStages(stage, c.b3_stageWarmStart, 1, activeColors, &graphColorBlocks, &graphBlockCounts, &activeColorIndices);
        stage = initColorStages(stage, c.b3_stageSolve, iterations, activeColors, &graphColorBlocks, &graphBlockCounts, &activeColorIndices);
        stage = initStage(stage, c.b3_stageIntegratePositions, bodyBlocks, bodyDim.count, no_color);
        stage = initColorStages(stage, c.b3_stageRelax, relax_iterations, activeColors, &graphColorBlocks, &graphBlockCounts, &activeColorIndices);
        stage = initColorStages(stage, c.b3_stageRestitution, 1, activeColors, &graphColorBlocks, &graphBlockCounts, &activeColorIndices);
        stage = initStage(stage, c.b3_stageStoreWideImpulses, convexBlocks, convexPrepareDim.count, no_color);
        stage = initStage(stage, c.b3_stageStoreImpulses, meshBlocks, meshPrepareDim.count, no_color);

        base.assert((@intFromPtr(stage) - @intFromPtr(stages)) / @sizeOf(SolverStage) == @as(usize, @intCast(stageCount)));

        base.assert(workerCount <= c.B3_MAX_WORKERS);

        stepContext.graph = graph;
        stepContext.activeColorCount = activeColorCount;
        stepContext.workerCount = workerCount;
        stepContext.stageCount = stageCount;
        stepContext.stages = stages;
        stepContext.bodyBlocks = bodyBlocks;
        stepContext.convexBlocks = convexBlocks;
        stepContext.meshBlocks = meshBlocks;
        stepContext.jointBlocks = jointBlocks;
        stepContext.graphBlocks = graphBlocks;
        stepContext.wideConstraints = wideConstraints;
        stepContext.wideContactCount = wideContactCount;
        stepContext.wideMeshConstraints = wideMeshConstraints;
        stepContext.wideMeshManifoldStarts = meshManifoldStarts;
        stepContext.meshLaneOrder = meshLaneOrder;
        stepContext.orchestratorIndex = c.B3_NULL_INDEX;
        atomic.storeU32(&stepContext.atomicSyncBits, 0);
        atomic.storeInt(&stepContext.orchestratorClaimed, 0);

        world.profile.solverSetup = c.b3GetMillisecondsAndReset(&setupTicks);

        stepContext.constraintTicks = c.b3GetTicks();

        const jointIdCapacity = c.b3GetIdCapacity(&world.jointIdPool);
        const contactIdCapacity = c.b3GetIdCapacity(&world.contactIdPool);
        for (0..@intCast(workerCount)) |i| {
            const taskContext = array.get(&world.taskContexts, @intCast(i));
            c.b3SetBitCountAndClear(&taskContext.jointStateBitSet, @bitCast(jointIdCapacity));
            c.b3SetBitCountAndClear(&taskContext.hitEventBitSet, @bitCast(contactIdCapacity));
            taskContext.hasHitEvents = false;
        }

        // Split an awake island. This modifies:
        // - stack allocator
        // - world island array and solver set
        // - island indices on bodies, contacts, and joints
        // I'm squeezing this task in here because it may be expensive and this is a safe place to put it.
        // Note: cannot split islands in parallel with FinalizeBodies
        if (world.splitIslandId != c.B3_NULL_INDEX) {
            c.b3AddTask(stepContext, c.b3_taskIslandSplit, c.b3SplitIslandTask, world);
        }

        for (stepContext.workerContexts[0..@intCast(workerCount)], 0..) |*workerContext, i| {
            workerContext.context = stepContext;
            workerContext.workerIndex = @intCast(i);

            c.b3AddTask(stepContext, c.b3_taskSolver, solverTask, workerContext);
        }
    }

    return true;
}

pub export fn b3BeginFinalize(world: *World, stepContext: *StepContext) void {
    world.splitIslandId = c.B3_NULL_INDEX;
    world.profile.constraints = c.b3GetMilliseconds(stepContext.constraintTicks);

    stepContext.transformTicks = c.b3GetTicks();

    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    const awakeBodyCount = stepContext.awakeBodyCount;
    base.assert(awakeBodyCount == awakeSet.*.bodySims.count);

    // Prepare the island bit set used in body finalization.
    const awakeIslandCount = awakeSet.*.islandSims.count;
    const taskContexts: [*]c.b3TaskContext = world.taskContexts.data;
    for (taskContexts[0..@intCast(world.workerCount)]) |*taskContext| {
        array.clear(&taskContext.sensorHits);
        c.b3SetBitCountAndClear(&taskContext.awakeIslandBitSet, @bitCast(awakeIslandCount));
        taskContext.splitIslandId = c.B3_NULL_INDEX;
        taskContext.splitSleepTime = 0.0;
    }

    c.b3ValidateNoMoved(&world.broadPhase);

    // Finalize bodies. Must happen after the constraint solver and after island splitting.
    c.b3StageParallelFor(world, c.b3_taskFinalize, finalizeBodiesTask, awakeBodyCount, 8, stepContext);
}

pub export fn b3BeginBullets(world: *World, stepContext: *StepContext) void {
    // Free in reverse order
    const overflow = &world.constraintGraph.colors[c.B3_OVERFLOW_INDEX];
    c.b3StackFree(&world.stack, stepContext.graphBlocks);
    c.b3StackFree(&world.stack, stepContext.jointBlocks);
    c.b3StackFree(&world.stack, stepContext.meshBlocks);
    c.b3StackFree(&world.stack, stepContext.convexBlocks);
    c.b3StackFree(&world.stack, stepContext.bodyBlocks);
    c.b3StackFree(&world.stack, stepContext.stages);
    c.b3StackFree(&world.stack, overflow.manifoldConstraints);
    c.b3StackFree(&world.stack, overflow.contactConstraints);
    c.b3StackFree(&world.stack, stepContext.wideMeshConstraints);
    c.b3StackFree(&world.stack, stepContext.wideMeshManifoldStarts);
    c.b3StackFree(&world.stack, stepContext.meshLaneOrder);
    c.b3StackFree(&world.stack, stepContext.wideConstraints);

    stepContext.graphBlocks = null;
    stepContext.jointBlocks = null;
    stepContext.meshBlocks = null;
    stepContext.convexBlocks = null;
    stepContext.bodyBlocks = null;
    stepContext.stages = null;
    stepContext.wideMeshConstraints = null;
    stepContext.wideMeshManifoldStarts = null;
    stepContext.meshLaneOrder = null;
    stepContext.wideConstraints = null;

    world.profile.transforms = c.b3GetMilliseconds(stepContext.transformTicks);

    const taskContexts: [*]c.b3TaskContext = world.taskContexts.data;
    const workerCount: usize = @intCast(world.workerCount);

    // Report joint events
    {
        const jointEventTicks = c.b3GetTicks();

        // Gather bits for all joints that have force/torque events
        const jointStateBitSet = &taskContexts[0].jointStateBitSet;
        for (taskContexts[1..workerCount]) |*taskContext| {
            c.b3InPlaceUnion(jointStateBitSet, &taskContext.jointStateBitSet);
        }

        {
            const wordCount = jointStateBitSet.blockCount;
            const bits = jointStateBitSet.bits;

            const jointArray = world.joints.data; // NULL when the world never had a joint
            const worldIndex0 = world.worldId;

            for (0..wordCount) |k| {
                var word = bits[k];
                while (word != 0) {
                    const ctz = ctz64(word);
                    const jointId: c_int = @intCast(64 * k + ctz);

                    base.assert(jointId < world.joints.capacity);

                    const joint: *c.b3Joint = jointArray + @as(usize, @intCast(jointId));

                    base.assert(joint.setIndex == c.b3_awakeSet);

                    const event: c.b3JointEvent = .{
                        .jointId = .{
                            .index1 = jointId + 1,
                            .world0 = worldIndex0,
                            .generation = joint.generation,
                        },
                        .userData = joint.userData,
                    };

                    array.push(&world.jointEvents, event);

                    // Clear the smallest set bit
                    word = word & (word - 1);
                }
            }
        }

        world.profile.jointEvents = c.b3GetMilliseconds(jointEventTicks);
    }

    // Report hit events
    {
        const hitTicks = c.b3GetTicks();

        base.assert(world.contactHitEvents.count == 0);

        // Fast path: if no worker flagged any hit-event candidates during b2StoreImpulsesTask, skip entirely.
        var anyHitEvents = false;
        for (taskContexts[0..workerCount]) |*taskContext| {
            if (taskContext.hasHitEvents) {
                anyHitEvents = true;
                break;
            }
        }

        if (anyHitEvents) {
            // Union per-worker bits into worker 0's bit set.
            const hitEventBitSet = &taskContexts[0].hitEventBitSet;
            for (taskContexts[1..workerCount]) |*taskContext| {
                if (taskContext.hasHitEvents) {
                    c.b3InPlaceUnion(hitEventBitSet, &taskContext.hitEventBitSet);
                }
            }

            const threshold = world.hitEventThreshold;
            const contactArray = world.contacts.data;
            const worldId = world.worldId;

            const wordCount = hitEventBitSet.blockCount;
            const bits = hitEventBitSet.bits;
            for (0..wordCount) |k| {
                var word = bits[k];
                while (word != 0) {
                    const ctz = ctz64(word);
                    const contactId: c_int = @intCast(64 * k + ctz);

                    const contact: *c.b3Contact = contactArray + @as(usize, @intCast(contactId));
                    base.assert(contact.setIndex == c.b3_awakeSet and contact.colorIndex != c.B3_NULL_INDEX);

                    const shapeA = array.get(&world.shapes, contact.shapeIdA);
                    const shapeB = array.get(&world.shapes, contact.shapeIdB);
                    const bodyA = array.get(&world.bodies, shapeA.bodyId);
                    const bodyB = array.get(&world.bodies, shapeB.bodyId);
                    const simA = c.b3GetBodySim(world, bodyA);
                    const simB = c.b3GetBodySim(world, bodyB);
                    const midCenter = c.b3LerpPosition(simA.*.center, simB.*.center, 0.5);

                    var event: c.b3ContactHitEvent = std.mem.zeroes(c.b3ContactHitEvent);
                    event.approachSpeed = threshold;

                    var found = false;
                    var triangleIndex: c_int = 0;
                    const manifoldCount: usize = @intCast(contact.manifoldCount);
                    const manifolds = contact.manifolds;
                    for (0..manifoldCount) |i| {
                        const manifold: *c.b3Manifold = manifolds + i;
                        const pointCount: usize = @intCast(manifold.pointCount);
                        for (manifold.points[0..pointCount]) |*mp| {
                            const approachSpeed = -mp.normalVelocity;

                            // Need to check total impulse because the point may be speculative and not colliding
                            if (approachSpeed > event.approachSpeed and mp.totalNormalImpulse > 0.0) {
                                event.approachSpeed = approachSpeed;
                                event.point = c.b3OffsetPos(midCenter, c.b3Lerp(mp.anchorA, mp.anchorB, 0.5));
                                event.normal = manifold.normal;
                                triangleIndex = mp.triangleIndex;
                                found = true;
                            }
                        }
                    }

                    if (found == true) {
                        event.shapeIdA = .{ .index1 = shapeA.id + 1, .world0 = worldId, .generation = shapeA.generation };
                        event.shapeIdB = .{ .index1 = shapeB.id + 1, .world0 = worldId, .generation = shapeB.generation };

                        event.contactId = .{
                            .index1 = contact.contactId + 1,
                            .world0 = worldId,
                            .padding = 0,
                            .generation = contact.generation,
                        };

                        // shapeB is never a compound today (asserted in b3CreateContact), so the
                        // childIndex argument is irrelevant for it. shapeA carries the compound.
                        event.userMaterialIdA = c.b3GetShapeUserMaterialId(shapeA, contact.childIndex, triangleIndex);
                        event.userMaterialIdB = c.b3GetShapeUserMaterialId(shapeB, 0, triangleIndex);

                        array.push(&world.contactHitEvents, event);
                    }

                    // Clear the smallest set bit
                    word = word & (word - 1);
                }
            }
        }

        world.profile.hitEvents = c.b3GetMilliseconds(hitTicks);
    }

    {
        const refitTicks = c.b3GetTicks();

        c.b3DynamicTree_Refit(&world.broadPhase.trees[c.b3_kinematicBody]);
        c.b3DynamicTree_Refit(&world.broadPhase.trees[c.b3_dynamicBody]);

        c.b3ValidateBroadPhase(&world.broadPhase);

        world.profile.refit = c.b3GetMilliseconds(refitTicks);
    }

    const bulletBodyCount = atomic.loadInt(&stepContext.bulletBodyCount);
    if (bulletBodyCount > 0) {
        stepContext.bulletTicks = c.b3GetTicks();

        // Fast bullet bodies
        // Note: a bullet body may be moving slow
        const minRange = 8;
        c.b3StageParallelFor(world, c.b3_taskContinuous, bulletBodyTask, bulletBodyCount, minRange, stepContext);
    }
}

pub export fn b3EndBullets(world: *World, stepContext: *StepContext) void {
    const awakeSet = c.b3GetSolverSet(world, c.b3_awakeSet);

    const bulletBodyCount = atomic.loadInt(&stepContext.bulletBodyCount);
    if (bulletBodyCount > 0) {
        // Serially enlarge broad-phase proxies for bullet shapes
        const broadPhase = &world.broadPhase;
        const dynamicTree = &broadPhase.trees[c.b3_dynamicBody];

        // Fast array access is important here
        const bodyArray: [*]c.b3Body = world.bodies.data;
        const bodySimArray: [*]c.b3BodySim = awakeSet.*.bodySims.data;
        const shapeArray: [*]c.b3Shape = world.shapes.data;
        const fatAABBs: [*]AABB = world.fatAABBs.data;

        // Serially enlarge broad-phase proxies for bullet shapes
        const bulletBodySimIndices: [*]c_int = stepContext.bulletBodies;

        // This loop has non-deterministic order but it shouldn't affect the result
        for (bulletBodySimIndices[0..@intCast(bulletBodyCount)]) |simIndex| {
            const bulletBodySim = &bodySimArray[@intCast(simIndex)];
            if ((bulletBodySim.flags & c.b3_enlargeBulletBounds) == 0) {
                continue;
            }

            // Clear flag
            bulletBodySim.flags &= ~@as(u32, c.b3_enlargeBulletBounds);

            const bodyId = bulletBodySim.bodyId;
            base.assert(0 <= bodyId and bodyId < world.bodies.count);
            const bulletBody = &bodyArray[@intCast(bodyId)];

            var shapeId = bulletBody.headShapeId;
            while (shapeId != c.B3_NULL_INDEX) {
                const shape = &shapeArray[@intCast(shapeId)];

                const proxyKey = shape.proxyKey;
                const proxyId = proxyKey >> 2; // B3_PROXY_ID
                validate((proxyKey & 3) == c.b3_dynamicBody); // B3_PROXY_TYPE

                const treeAABB = c.b3DynamicTree_GetAABB(dynamicTree, proxyId);
                const shapeFatAABB = fatAABBs[@intCast(shapeId)];

                if (c.b3AABB_Contains(treeAABB, shapeFatAABB) == false) {
                    c.b3DynamicTree_EnlargeProxy(dynamicTree, proxyId, shapeFatAABB);
                }

                shapeId = shape.nextShapeId;
            }
        }

        world.profile.bullets = c.b3GetMilliseconds(stepContext.bulletTicks);
    }

    c.b3StackFree(&world.stack, stepContext.bulletBodies);
    stepContext.bulletBodies = null;
    atomic.storeInt(&stepContext.bulletBodyCount, 0);

    const taskContexts: [*]c.b3TaskContext = world.taskContexts.data;

    // Report sensor hits. This may include bullets sensor hits.
    {
        const sensorHitTicks = c.b3GetTicks();

        const workerCount = world.workerCount;
        base.assert(workerCount == world.taskContexts.count);

        for (taskContexts[0..@intCast(workerCount)]) |*taskContext| {
            const hitCount: usize = @intCast(taskContext.sensorHits.count);
            const hits = taskContext.sensorHits.data; // NULL until a worker records a hit

            for (0..hitCount) |j| {
                const hit = hits[j];
                const sensorShape = array.get(&world.shapes, hit.sensorId);
                const visitor = array.get(&world.shapes, hit.visitorId);

                const sensor = array.get(&world.sensors, sensorShape.sensorIndex);
                const shapeRef: c.b3Visitor = .{
                    .shapeId = hit.visitorId,
                    .generation = visitor.generation,
                };
                array.push(&sensor.hits, shapeRef);
            }
        }

        world.profile.sensorHits = c.b3GetMilliseconds(sensorHitTicks);
    }

    // Island sleeping
    // This must be done last because putting islands to sleep invalidates the enlarged body bits.
    // todo_erin figure out how to do this in parallel with tree refit
    if (world.enableSleep == true) {
        const sleepTicks = c.b3GetTicks();

        // Collect split island candidate for the next time step. No need to split if sleeping is disabled.
        base.assert(world.splitIslandId == c.B3_NULL_INDEX);
        var splitSleepTimer: f32 = 0.0;
        for (taskContexts[0..@intCast(world.workerCount)]) |*taskContext| {
            if (taskContext.splitIslandId != c.B3_NULL_INDEX and taskContext.splitSleepTime >= splitSleepTimer) {
                base.assert(taskContext.splitSleepTime > 0.0);

                // Tie breaking for determinism. Largest island id wins. Needed due to work stealing.
                if (taskContext.splitSleepTime == splitSleepTimer and taskContext.splitIslandId < world.splitIslandId) {
                    continue;
                }

                world.splitIslandId = taskContext.splitIslandId;
                splitSleepTimer = taskContext.splitSleepTime;
            }
        }

        const awakeIslandBitSet = &taskContexts[0].awakeIslandBitSet;
        for (taskContexts[1..@intCast(world.workerCount)]) |*taskContext| {
            c.b3InPlaceUnion(awakeIslandBitSet, &taskContext.awakeIslandBitSet);
        }

        // Need to process in reverse because this moves islands to sleeping solver sets.
        const islands = awakeSet.*.islandSims.data;
        const count = awakeSet.*.islandSims.count;
        var islandIndex = count - 1;
        while (islandIndex >= 0) : (islandIndex -= 1) {
            if (c.b3GetBit(awakeIslandBitSet, @bitCast(islandIndex)) == true) {
                // this island is still awake
                continue;
            }

            const island: *c.b3IslandSim = islands + @as(usize, @intCast(islandIndex));
            const islandId = island.islandId;

            c.b3TrySleepIsland(world, islandId);
        }

        c.b3ValidateSolverSets(world);

        world.profile.sleepIslands = c.b3GetMilliseconds(sleepTicks);
    }
}

test "computeBlockCount sizes blocks as the C" {
    try std.testing.expectEqual(BlockDim{ .size = 0, .count = 0 }, computeBlockCount(0, 4, 16));
    try std.testing.expectEqual(BlockDim{ .size = 4, .count = 3 }, computeBlockCount(10, 4, 16));
    // 1000 > 4 * 16: size grows to ceil(1000 / 16) = 63, count ceil(1000 / 63) = 16
    try std.testing.expectEqual(BlockDim{ .size = 63, .count = 16 }, computeBlockCount(1000, 4, 16));
    try std.testing.expectEqual(@as(c_int, 1), getWorkerStartIndex(1, 3, 4));
    try std.testing.expectEqual(@as(c_int, c.B3_NULL_INDEX), getWorkerStartIndex(3, 3, 4));
    // 10 blocks over 4 workers: 2 each, remainder 2 goes to the first two
    try std.testing.expectEqual(@as(c_int, 8), getWorkerStartIndex(3, 10, 4));
}
