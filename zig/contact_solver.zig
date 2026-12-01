//! Port of src/contact_solver.c: the scalar solver for the overflow color, and the
//! convex/mesh entry points that dispatch to the 4- or 8-wide kernels (zig/wide.zig).
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const has_width_8 = @import("simd.zig").has_width_8;
const c = base.c;

const Vec3 = c.b3Vec3;
const BodyState = c.b3BodyState;

const flt_max = std.math.floatMax(f32);
const flt_epsilon = std.math.floatEps(f32);
const overflow_index: usize = c.B3_OVERFLOW_INDEX;
const dynamic_flag: u32 = c.b3_dynamicFlag;
const had_time_of_impact: u32 = c.b3_hadTimeOfImpact;
const contact_static_flag: u32 = c.b3_contactStaticFlag;
const sim_enable_hit_event: u32 = c.b3_simEnableHitEvent;

// The length-unit constants of constants.h / contact_solver.h; B3_LINEAR_SLOP calls
// b3GetLengthUnitsPerMeter(), so translate-c cannot fold them.
pub fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

pub fn speculativeDistance() f32 {
    return 4.0 * linearSlop();
}

pub fn toiRigidSeparation() f32 {
    return 0.01 * linearSlop();
}

pub fn toiRigidSeparationLimit() f32 {
    return -(1.0 * linearSlop()) - linearSlop();
}

fn len(count: c_int) usize {
    return @intCast(count);
}

/// ptr[0..count] for a C array that is NULL when empty (b3Alloc(0)), which Zig will not slice.
fn items(ptr: anytype, count: c_int) []std.meta.Child(@TypeOf(ptr)) {
    if (count == 0) return &.{};
    return ptr[0..len(count)];
}

fn overflowColor(world: *c.b3World) *c.b3GraphColor {
    return &world.constraintGraph.colors[overflow_index];
}

/// A null body index reads and writes a dummy (static bodies have no solver body).
fn stateOrDummy(states: [*]BodyState, index: c_int, dummy: *BodyState) *BodyState {
    return if (index == c.B3_NULL_INDEX) dummy else &states[@intCast(index)];
}

// contact separation for sub-stepping
// s = s0 + dot(cB + rB - cA - rA, normal)
// normal is held constant
// body positions c can translation and anchors r can rotate
// s(t) = s0 + dot(cB(t) + rB(t) - cA(t) - rA(t), normal)
// s(t) = s0 + dot(cB0 + dpB + rot(dqB, rB0) - cA0 - dpA - rot(dqA, rA0), normal)
// s(t) = s0 + dot(cB0 - cA0, normal) + dot(dpB - dpA + rot(dqB, rB0) - rot(dqA, rA0), normal)
// s_base = s0 + dot(cB0 - cA0, normal)

// Prepare overflow constraints
pub export fn b3PrepareContacts_Overflow(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;
    const bodySims = context.sims;
    const states = context.states;

    const warmStartScale: f32 = if (world.enableWarmStarting) 1.0 else 0.0;
    var anyRestitution = false;

    // Used for friction center weighting.
    const invTau = 1.0 / speculativeDistance();

    const overflow = overflowColor(world);
    const manifoldBase = overflow.manifoldConstraints;
    const contactConstraints = overflow.contactConstraints;
    const specs = overflow.contacts.data;

    for (0..len(overflow.contacts.count)) |index| {
        const contactConstraint = &contactConstraints[index];

        const contactId = specs[index].contactId;
        const contact = array.get(&world.contacts, contactId);
        base.assert(contact.contactId == contactId);

        const indexA = c.b3DecodeAwakeIndex(contact.encodedBodySimA);
        const indexB = c.b3DecodeAwakeIndex(contact.encodedBodySimB);

        c.b3PrepareRecycledContact(contact, bodySims, context.staticSims);

        var simFlags: u32 = 0;

        // Body A data
        var mA: f32 = 0.0;
        var iA = c.b3Mat3_zero;
        if (indexA != c.B3_NULL_INDEX) {
            const simA = &bodySims[@intCast(indexA)];
            mA = simA.invMass;
            iA = simA.invInertiaWorld;
            simFlags |= simA.flags;
        }

        // Body B data
        var mB: f32 = 0.0;
        var iB = c.b3Mat3_zero;
        if (indexB != c.B3_NULL_INDEX) {
            const simB = &bodySims[@intCast(indexB)];
            mB = simB.invMass;
            iB = simB.invInertiaWorld;
            simFlags |= simB.flags;
        }

        // When a body has a TOI event, we make the contact rigid by putting it slightly into the speculative band.
        const separationFloor = if ((simFlags & had_time_of_impact) != 0) toiRigidSeparation() else -flt_max;

        const manifoldCount = contact.manifoldCount;
        contactConstraint.contact = contact;
        contactConstraint.manifoldCount = manifoldCount;
        contactConstraint.indexA = indexA;
        contactConstraint.indexB = indexB;
        contactConstraint.invIA = iA;
        contactConstraint.invMassA = mA;
        contactConstraint.invIB = iB;
        contactConstraint.invMassB = mB;
        contactConstraint.rollingMass = c.b3InvertMatrix(c.b3AddMM(iA, iB));
        contactConstraint.softness = if ((contact.flags & contact_static_flag) != 0) context.staticSoftness else context.contactSoftness;
        contactConstraint.friction = contact.friction;
        contactConstraint.restitution = contact.restitution;
        contactConstraint.rollingResistance = contact.rollingResistance;

        // Only sample contact point normal velocity if needed.
        const haveRestitution = contact.restitution > 0.0;
        const hitEvents = (contact.flags & sim_enable_hit_event) != 0;
        const sampleVelocity = haveRestitution or hitEvents;
        anyRestitution = anyRestitution or haveRestitution;

        var vA = c.b3Vec3_zero;
        var wA = c.b3Vec3_zero;
        var vB = c.b3Vec3_zero;
        var wB = c.b3Vec3_zero;

        if (sampleVelocity) {
            if (indexA != c.B3_NULL_INDEX) {
                vA = states[@intCast(indexA)].linearVelocity;
                wA = states[@intCast(indexA)].angularVelocity;
            }

            if (indexB != c.B3_NULL_INDEX) {
                vB = states[@intCast(indexB)].linearVelocity;
                wB = states[@intCast(indexB)].angularVelocity;
            }
        }

        const manifoldConstraints = manifoldBase + @as(usize, @intCast(specs[index].manifoldStart));
        contactConstraint.constraints = manifoldConstraints;

        for (items(contact.manifolds, manifoldCount), items(manifoldConstraints, manifoldCount)) |*manifold, *constraint| {
            const pointCount = manifold.pointCount;
            const normal = manifold.normal;
            const tangent1 = c.b3Perp(normal);
            const tangent2 = c.b3Cross(tangent1, normal);

            constraint.pointCount = pointCount;
            constraint.normal = normal;
            constraint.tangent1 = tangent1;
            constraint.tangent2 = tangent2;

            // Stiffer for static contacts to avoid bodies getting pushed through the ground
            constraint.tangentVelocity1 = c.b3Dot(contact.tangentVelocity, constraint.tangent1);
            constraint.tangentVelocity2 = c.b3Dot(contact.tangentVelocity, constraint.tangent2);

            var centerA = c.b3Vec3_zero;
            var centerB = c.b3Vec3_zero;
            var totalFrictionWeight: f32 = 0.0;

            for (constraint.points[0..len(pointCount)], manifold.points[0..len(pointCount)]) |*cp, *mp| {
                // Copy data from manifold point
                cp.rA = mp.anchorA;
                cp.rB = mp.anchorB;

                var s = mp.separation;
                if (s > toiRigidSeparationLimit()) {
                    s = c.b3MaxFloat(s, separationFloor);
                }

                cp.baseSeparation = s - c.b3Dot(c.b3Sub(cp.rB, cp.rA), normal);
                cp.normalImpulse = warmStartScale * mp.normalImpulse;
                cp.totalNormalImpulse = 0.0;
                cp.restitutionImpulse = 0.0;

                const rA = cp.rA;
                const rB = cp.rB;

                const rnA = c.b3Cross(rA, normal);
                const rnB = c.b3Cross(rB, normal);
                const kNormal = mA + mB + c.b3Dot(rnA, c.b3MulMV(iA, rnA)) + c.b3Dot(rnB, c.b3MulMV(iB, rnB));
                cp.normalMass = if (kNormal > 0.0) 1.0 / kNormal else 0.0;

                // Only compute the normal velocity terms if needed.
                if (sampleVelocity) {
                    const vrA = c.b3Add(vA, c.b3Cross(wA, rA));
                    const vrB = c.b3Add(vB, c.b3Cross(wB, rB));
                    const vn = c.b3Dot(normal, c.b3Sub(vrB, vrA));

                    cp.relativeVelocity = vn;
                    mp.normalVelocity = if (hitEvents) vn else 0.0;
                } else {
                    cp.relativeVelocity = 0.0;
                    mp.normalVelocity = 0.0;
                }

                // C0 friction center decay. Needed to prevent spinning top drift (GyroscopicPrecession sample).
                // Contacts with separation greater than twice the speculative distance only matter for CCD and
                // should not contribute to the friction center. They are not important for jitter reduction. Closer
                // points may begin to touch on and off, so the friction center needs to move smoothly.
                // Epsilon to avoid a branch below (or divide by zero). Small enough to get washed out normally.
                //
                // Dirk suggested to weight the points by their normal impulse. This would use the total impulse from
                // the previous time step. I suspect this could jump around if the active point set jitters, leading
                // to a limit cycle.
                const weight = c.b3ClampFloat(2.0 - s * invTau, c.B3_MIN_FRICTION_WEIGHT, 1.0);
                centerA = c.b3MulAdd(centerA, weight, rA);
                centerB = c.b3MulAdd(centerB, weight, rB);
                totalFrictionWeight += weight;
            }

            const invWeight = 1.0 / totalFrictionWeight;
            centerA = c.b3MulSV(invWeight, centerA);
            centerB = c.b3MulSV(invWeight, centerB);
            constraint.centerA = centerA;
            constraint.centerB = centerB;

            for (constraint.points[0..len(pointCount)]) |*cp| {
                cp.leverArm = c.b3Distance(cp.rA, centerA);
            }

            const rtA1 = c.b3Cross(centerA, tangent1);
            const rtA2 = c.b3Cross(centerA, tangent2);
            const rtB1 = c.b3Cross(centerB, tangent1);
            const rtB2 = c.b3Cross(centerB, tangent2);

            {
                var k: c.b3Matrix2 = undefined;
                k.cx.x = mA + mB + c.b3Dot(rtA1, c.b3MulMV(iA, rtA1)) + c.b3Dot(rtB1, c.b3MulMV(iB, rtB1));
                k.cy.y = mA + mB + c.b3Dot(rtA2, c.b3MulMV(iA, rtA2)) + c.b3Dot(rtB2, c.b3MulMV(iB, rtB2));
                k.cx.y = c.b3Dot(rtA1, c.b3MulMV(iA, rtA2)) + c.b3Dot(rtB1, c.b3MulMV(iB, rtB2));
                k.cy.x = k.cx.y;

                constraint.tangentMass = c.b3Invert2(k);
                constraint.frictionImpulse.x = warmStartScale * c.b3Dot(manifold.frictionImpulse, tangent1);
                constraint.frictionImpulse.y = warmStartScale * c.b3Dot(manifold.frictionImpulse, tangent2);
            }

            {
                const k = c.b3Dot(normal, c.b3MulMV(c.b3AddMM(iA, iB), normal));
                constraint.twistMass = if (k > 0.0) 1.0 / k else 0.0;
                constraint.twistImpulse = warmStartScale * manifold.twistImpulse;
            }

            constraint.rollingImpulse = c.b3MulSV(warmStartScale, manifold.rollingImpulse);
        }
    }

    if (anyRestitution) {
        @atomicStore(c_int, &context.anyRestitution.value, 1, .seq_cst);
    }
}

pub export fn b3WarmStartContacts_Overflow(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;
    const color = overflowColor(world);
    const awakeSet: *c.b3SolverSet = c.b3GetSolverSet(world, c.b3_awakeSet);
    const states = awakeSet.bodyStates.data;

    // This is a dummy state to represent a static body because static bodies don't have a solver body.
    var dummyState = c.b3_identityBodyState;

    for (items(color.contactConstraints, color.contacts.count)) |*contactConstraint| {
        var linearImpulse = c.b3Vec3_zero;
        var angularImpulseA = c.b3Vec3_zero;
        var angularImpulseB = c.b3Vec3_zero;

        for (items(contactConstraint.constraints, contactConstraint.manifoldCount)) |*constraint| {
            // Normal impulses
            const normal = constraint.normal;
            var totalNormalImpulse: f32 = 0.0;
            var momentA = c.b3Vec3_zero;
            var momentB = c.b3Vec3_zero;

            for (constraint.points[0..len(constraint.pointCount)]) |*cp| {
                // fixed anchors
                totalNormalImpulse += cp.normalImpulse;
                momentA = c.b3MulAdd(momentA, cp.normalImpulse, cp.rA);
                momentB = c.b3MulAdd(momentB, cp.normalImpulse, cp.rB);
            }

            // Central friction
            var frictionImpulse = c.b3MulSV(constraint.frictionImpulse.x, constraint.tangent1);
            frictionImpulse = c.b3MulAdd(frictionImpulse, constraint.frictionImpulse.y, constraint.tangent2);

            linearImpulse = c.b3Add(linearImpulse, c.b3MulAdd(frictionImpulse, totalNormalImpulse, normal));

            // Central twist friction
            const twistImpulse = c.b3MulSV(constraint.twistImpulse, normal);

            const angularA = c.b3Add(c.b3Add(c.b3Cross(momentA, normal), c.b3Cross(constraint.centerA, frictionImpulse)), twistImpulse);
            const angularB = c.b3Add(c.b3Add(c.b3Cross(momentB, normal), c.b3Cross(constraint.centerB, frictionImpulse)), twistImpulse);

            // Rolling resistance
            angularImpulseA = c.b3Add(angularImpulseA, c.b3Add(angularA, constraint.rollingImpulse));
            angularImpulseB = c.b3Add(angularImpulseB, c.b3Add(angularB, constraint.rollingImpulse));
        }

        const stateA = stateOrDummy(states, contactConstraint.indexA, &dummyState);
        const stateB = stateOrDummy(states, contactConstraint.indexB, &dummyState);

        if ((stateA.flags & dynamic_flag) != 0) {
            stateA.linearVelocity = c.b3MulSub(stateA.linearVelocity, contactConstraint.invMassA, linearImpulse);
            stateA.angularVelocity = c.b3Sub(stateA.angularVelocity, c.b3MulMV(contactConstraint.invIA, angularImpulseA));
        }

        if ((stateB.flags & dynamic_flag) != 0) {
            stateB.linearVelocity = c.b3MulAdd(stateB.linearVelocity, contactConstraint.invMassB, linearImpulse);
            stateB.angularVelocity = c.b3Add(stateB.angularVelocity, c.b3MulMV(contactConstraint.invIB, angularImpulseB));
        }
    }
}

/// Current separation of a point: s = dot(dp + rot(dqB, rB) - rot(dqA, rA), normal) + base.
/// Subject to round-off error if the anchor is far from the body center of mass.
fn currentSeparation(dp: Vec3, dqA: c.b3Quat, dqB: c.b3Quat, cp: *const c.b3ManifoldConstraintPoint, normal: Vec3) f32 {
    const ds = c.b3Add(dp, c.b3Sub(c.b3RotateVector(dqB, cp.rB), c.b3RotateVector(dqA, cp.rA)));
    return c.b3Dot(ds, normal) + cp.baseSeparation;
}

// Merged normal and friction loops. This is much more stable for the Jenga stack.
// Solve the non-penetration constraints with the soft bias. No friction and no restitution.
pub export fn b3PushContacts_Overflow(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;
    const color = overflowColor(world);
    const states = context.states;

    // This is a dummy state to represent a static body because static bodies have no solver body.
    var dummyState = c.b3_identityBodyState;

    const inv_h = context.inv_h;
    const contactSpeed = world.contactSpeed;

    for (items(color.contactConstraints, color.contacts.count)) |*contactConstraint| {
        const mA = contactConstraint.invMassA;
        const iA = contactConstraint.invIA;
        const mB = contactConstraint.invMassB;
        const iB = contactConstraint.invIB;

        const stateA = stateOrDummy(states, contactConstraint.indexA, &dummyState);
        var vA = stateA.linearVelocity;
        var wA = stateA.angularVelocity;
        const dqA = stateA.deltaRotation;

        const stateB = stateOrDummy(states, contactConstraint.indexB, &dummyState);
        var vB = stateB.linearVelocity;
        var wB = stateB.angularVelocity;
        const dqB = stateB.deltaRotation;

        const dp = c.b3Sub(stateB.deltaPosition, stateA.deltaPosition);
        const softness = contactConstraint.softness;

        for (items(contactConstraint.constraints, contactConstraint.manifoldCount)) |*constraint| {
            const normal = constraint.normal;

            for (constraint.points[0..len(constraint.pointCount)]) |*cp| {
                // Fixed anchor points for applying impulses
                const rA = cp.rA;
                const rB = cp.rB;

                const s = currentSeparation(dp, dqA, dqB, cp, normal);

                var velocityBias: f32 = undefined;
                var massScale: f32 = undefined;
                var impulseScale: f32 = undefined;
                if (s > 0.0) {
                    // speculative bias is positive
                    velocityBias = s * inv_h;
                    massScale = 1.0;
                    impulseScale = 0.0;
                } else {
                    // overlap bias is negative
                    velocityBias = c.b3MaxFloat(softness.massScale * softness.biasRate * s, -contactSpeed);
                    massScale = softness.massScale;
                    impulseScale = softness.impulseScale;
                }

                // relative normal velocity at contact
                const vrA = c.b3Add(vA, c.b3Cross(wA, rA));
                const vrB = c.b3Add(vB, c.b3Cross(wB, rB));
                const vn = c.b3Dot(c.b3Sub(vrB, vrA), normal);

                // incremental normal impulse
                var deltaImpulse = -cp.normalMass * (massScale * vn + velocityBias) - impulseScale * cp.normalImpulse;

                // clamp the accumulated impulse
                const newImpulse = c.b3MaxFloat(cp.normalImpulse + deltaImpulse, 0.0);
                deltaImpulse = newImpulse - cp.normalImpulse;
                cp.normalImpulse = newImpulse;

                // apply normal impulse
                const P = c.b3MulSV(deltaImpulse, normal);
                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));

                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
            }
        }

        if ((stateA.flags & dynamic_flag) != 0) {
            stateA.linearVelocity = vA;
            stateA.angularVelocity = wA;
        }

        if ((stateB.flags & dynamic_flag) != 0) {
            stateB.linearVelocity = vB;
            stateB.angularVelocity = wB;
        }
    }
}

// Solve contacts: normal, friction and rolling resistance.
pub export fn b3SolveContacts_Overflow(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;
    const color = overflowColor(world);
    const states = context.states;

    // This is a dummy state to represent a static body because static bodies have no solver body.
    var dummyState = c.b3_identityBodyState;

    const inv_h = context.inv_h;

    for (items(color.contactConstraints, color.contacts.count)) |*contactConstraint| {
        const mA = contactConstraint.invMassA;
        const iA = contactConstraint.invIA;
        const mB = contactConstraint.invMassB;
        const iB = contactConstraint.invIB;

        const stateA = stateOrDummy(states, contactConstraint.indexA, &dummyState);
        var vA = stateA.linearVelocity;
        var wA = stateA.angularVelocity;
        const dqA = stateA.deltaRotation;

        const stateB = stateOrDummy(states, contactConstraint.indexB, &dummyState);
        var vB = stateB.linearVelocity;
        var wB = stateB.angularVelocity;
        const dqB = stateB.deltaRotation;

        const dp = c.b3Sub(stateB.deltaPosition, stateA.deltaPosition);
        const friction = contactConstraint.friction;
        const rollingResistance = contactConstraint.rollingResistance;

        for (items(contactConstraint.constraints, contactConstraint.manifoldCount)) |*constraint| {
            const normal = constraint.normal;

            var totalNormalImpulse: f32 = 0.0;
            var totalTwistLimit: f32 = 0.0;

            for (constraint.points[0..len(constraint.pointCount)]) |*cp| {
                // Fixed anchor points for applying impulses
                const rA = cp.rA;
                const rB = cp.rB;

                const s = currentSeparation(dp, dqA, dqB, cp, normal);

                // speculative bias, zero when overlapped
                const velocityBias: f32 = if (s > 0.0) s * inv_h else 0.0;

                // relative normal velocity at contact
                const vrA = c.b3Add(vA, c.b3Cross(wA, rA));
                const vrB = c.b3Add(vB, c.b3Cross(wB, rB));
                const vn = c.b3Dot(c.b3Sub(vrB, vrA), normal);

                // incremental normal impulse
                var deltaImpulse = -cp.normalMass * (vn + velocityBias);

                // clamp the accumulated impulse
                const newImpulse = c.b3MaxFloat(cp.normalImpulse + deltaImpulse, 0.0);
                deltaImpulse = newImpulse - cp.normalImpulse;
                cp.normalImpulse = newImpulse;
                cp.totalNormalImpulse += newImpulse;
                totalNormalImpulse += newImpulse;
                totalTwistLimit += cp.leverArm * newImpulse;

                // apply normal impulse
                const P = c.b3MulSV(deltaImpulse, normal);
                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));

                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
            }

            // Central twist friction
            {
                const twistSpeed = c.b3Dot(constraint.normal, c.b3Sub(wB, wA));
                const maxImpulse = friction * totalTwistLimit;
                var deltaImpulse = -constraint.twistMass * twistSpeed;
                const oldImpulse = constraint.twistImpulse;
                constraint.twistImpulse = c.b3ClampFloat(oldImpulse + deltaImpulse, -maxImpulse, maxImpulse);
                deltaImpulse = constraint.twistImpulse - oldImpulse;

                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3MulSV(deltaImpulse, constraint.normal)));
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3MulSV(deltaImpulse, constraint.normal)));
            }

            // Rolling resistance
            if (rollingResistance > 0.0) {
                var deltaImpulse = c.b3Neg(c.b3MulMV(contactConstraint.rollingMass, c.b3Sub(wB, wA)));
                const oldImpulse = constraint.rollingImpulse;
                constraint.rollingImpulse = c.b3Add(oldImpulse, deltaImpulse);

                const maxImpulse = rollingResistance * totalNormalImpulse;
                const magSqr = c.b3Dot(constraint.rollingImpulse, constraint.rollingImpulse);
                if (magSqr > maxImpulse * maxImpulse + flt_epsilon) {
                    constraint.rollingImpulse = c.b3MulSV(maxImpulse / @sqrt(magSqr), constraint.rollingImpulse);
                }

                deltaImpulse = c.b3Sub(constraint.rollingImpulse, oldImpulse);

                wA = c.b3Sub(wA, c.b3MulMV(iA, deltaImpulse));
                wB = c.b3Add(wB, c.b3MulMV(iB, deltaImpulse));
            }

            // Central friction
            {
                const tangent1 = constraint.tangent1;
                const tangent2 = constraint.tangent2;

                // Fixed anchor points for applying impulses
                const rA = constraint.centerA;
                const rB = constraint.centerB;

                // Relative tangent velocity at contact
                const vrA = c.b3Add(vA, c.b3Cross(wA, rA));
                const vrB = c.b3Add(vB, c.b3Cross(wB, rB));
                const vr = c.b3Sub(vrB, vrA);
                const vt: c.b3Vec2 = .{
                    .x = c.b3Dot(vr, tangent1) - constraint.tangentVelocity1,
                    .y = c.b3Dot(vr, tangent2) - constraint.tangentVelocity2,
                };

                // Incremental tangent impulse
                const tm = c.b3MulMV2(constraint.tangentMass, vt);
                var deltaImpulse: c.b3Vec2 = .{ .x = -tm.x, .y = -tm.y };
                var newImpulse: c.b3Vec2 = .{
                    .x = constraint.frictionImpulse.x + deltaImpulse.x,
                    .y = constraint.frictionImpulse.y + deltaImpulse.y,
                };

                const maxImpulse = friction * totalNormalImpulse;

                // Clamp the accumulated impulse
                const lengthSquared = c.b3Dot2(newImpulse, newImpulse);
                if (lengthSquared > maxImpulse * maxImpulse) {
                    const scale = maxImpulse / @sqrt(lengthSquared);
                    newImpulse.x *= scale;
                    newImpulse.y *= scale;
                }
                deltaImpulse = c.b3Sub2(newImpulse, constraint.frictionImpulse);
                constraint.frictionImpulse = newImpulse;

                // Apply delta impulse
                const P = c.b3Blend2(deltaImpulse.x, tangent1, deltaImpulse.y, tangent2);
                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));
                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
            }
        }

        if ((stateA.flags & dynamic_flag) != 0) {
            stateA.linearVelocity = vA;
            stateA.angularVelocity = wA;
        }

        if ((stateB.flags & dynamic_flag) != 0) {
            stateB.linearVelocity = vB;
            stateB.angularVelocity = wB;
        }
    }
}

pub export fn b3ApplyRestitution_Overflow(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;
    const color = overflowColor(world);
    const states = context.states;

    const threshold = world.restitutionThreshold;
    const inv_h = context.inv_h;
    const propagate = world.enableRestitutionPropagation;

    var dummyState = c.b3_identityBodyState;

    for (items(color.contactConstraints, color.contacts.count)) |*contactConstraint| {
        const restitution = contactConstraint.restitution;
        if (propagate == false and restitution == 0.0) continue;

        const mA = contactConstraint.invMassA;
        const iA = contactConstraint.invIA;
        const mB = contactConstraint.invMassB;
        const iB = contactConstraint.invIB;

        const stateA = stateOrDummy(states, contactConstraint.indexA, &dummyState);
        var vA = stateA.linearVelocity;
        var wA = stateA.angularVelocity;
        const dqA = stateA.deltaRotation;

        const stateB = stateOrDummy(states, contactConstraint.indexB, &dummyState);
        var vB = stateB.linearVelocity;
        var wB = stateB.angularVelocity;
        const dqB = stateB.deltaRotation;

        const dp = c.b3Sub(stateB.deltaPosition, stateA.deltaPosition);

        for (items(contactConstraint.constraints, contactConstraint.manifoldCount)) |*constraint| {
            const normal = constraint.normal;

            for (constraint.points[0..len(constraint.pointCount)]) |*cp| {
                const rA = cp.rA;
                const rB = cp.rB;

                // The total normal impulse is 0 for speculative points.
                const compressionImpulse = cp.totalNormalImpulse - cp.restitutionImpulse;
                const armed = restitution > 0.0 and cp.relativeVelocity < -threshold and compressionImpulse > 0.0;

                var velocityBias: f32 = undefined;
                if (armed) {
                    velocityBias = restitution * cp.relativeVelocity;
                } else {
                    const s = currentSeparation(dp, dqA, dqB, cp, normal);
                    velocityBias = if (s > 0.0) s * inv_h else 0.0;
                }

                const vrA = c.b3Add(vA, c.b3Cross(wA, rA));
                const vrB = c.b3Add(vB, c.b3Cross(wB, rB));
                const vn = c.b3Dot(c.b3Sub(vrB, vrA), normal);

                var impulse = -cp.normalMass * (vn + velocityBias);

                const newImpulse = c.b3MaxFloat(cp.normalImpulse + impulse, 0.0);
                impulse = newImpulse - cp.normalImpulse;

                const approachImpulse = c.b3MinFloat(c.b3MaxFloat(-cp.normalMass * vn, 0.0), c.b3MaxFloat(impulse, 0.0));

                if (armed) {
                    // Poisson kinetic restitution guarantees no energy gain.
                    const allowance = restitution * (compressionImpulse + approachImpulse) - cp.restitutionImpulse;
                    impulse = c.b3MinFloat(impulse, approachImpulse + c.b3MaxFloat(allowance, 0.0));
                }

                cp.normalImpulse += impulse;
                cp.restitutionImpulse += impulse - approachImpulse;
                cp.totalNormalImpulse += impulse;

                const P = c.b3MulSV(impulse, normal);
                vA = c.b3MulSub(vA, mA, P);
                wA = c.b3Sub(wA, c.b3MulMV(iA, c.b3Cross(rA, P)));

                vB = c.b3MulAdd(vB, mB, P);
                wB = c.b3Add(wB, c.b3MulMV(iB, c.b3Cross(rB, P)));
            }
        }

        if ((stateA.flags & dynamic_flag) != 0) {
            stateA.linearVelocity = vA;
            stateA.angularVelocity = wA;
        }

        if ((stateB.flags & dynamic_flag) != 0) {
            stateB.linearVelocity = vB;
            stateB.angularVelocity = wB;
        }
    }
}

pub export fn b3StoreImpulses_Overflow(context: *c.b3StepContext) void {
    const world: *c.b3World = context.world;
    const overflow = overflowColor(world);

    const taskContext: *c.b3TaskContext = world.taskContexts.data;
    const hitEventBitSet = &taskContext.hitEventBitSet;
    var hasHitEvents = taskContext.hasHitEvents;
    const negHitThreshold = -world.hitEventThreshold;

    for (items(overflow.contactConstraints, overflow.contacts.count)) |*contactConstraint| {
        // Having this contact pointer simplifies impulse storage
        const contact: *c.b3Contact = contactConstraint.contact;

        const manifoldCount = contactConstraint.manifoldCount;
        base.assert(manifoldCount == contact.manifoldCount);

        const checkHitEvents = (contact.flags & sim_enable_hit_event) != 0;
        var flagged = false;

        for (items(contact.manifolds, manifoldCount), items(contactConstraint.constraints, manifoldCount)) |*manifold, *constraint| {
            manifold.twistImpulse = constraint.twistImpulse;
            manifold.frictionImpulse = c.b3Blend2(constraint.frictionImpulse.x, constraint.tangent1, constraint.frictionImpulse.y, constraint.tangent2);
            manifold.rollingImpulse = constraint.rollingImpulse;

            const count = constraint.pointCount;
            base.assert(count == manifold.pointCount);
            for (constraint.points[0..len(count)], manifold.points[0..len(count)]) |*cp, *mp| {
                mp.normalImpulse = cp.normalImpulse;
                mp.totalNormalImpulse = cp.totalNormalImpulse;

                if (checkHitEvents and flagged == false and mp.normalVelocity < negHitThreshold and mp.totalNormalImpulse > 0.0) {
                    c.b3SetBit(hitEventBitSet, @intCast(contact.contactId));
                    hasHitEvents = true;
                    flagged = true;
                }
            }
        }
    }

    taskContext.hasHitEvents = hasHitEvents;
}

// The convex and mesh entry points: 8 wide when the world runs AVX2, else 4 wide.

fn wide8(context: *c.b3StepContext) bool {
    return has_width_8 and context.world.*.simdWidth == 8;
}

pub export fn b3PrepareContacts_Convex(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3PrepareContacts_ConvexW8(block, context);
    c.b3PrepareContacts_ConvexW4(block, context);
}

pub export fn b3WarmStartContacts_Convex(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3WarmStartContacts_ConvexW8(block, context);
    c.b3WarmStartContacts_ConvexW4(block, context);
}

pub export fn b3PushContacts_Convex(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3PushContacts_ConvexW8(block, context);
    c.b3PushContacts_ConvexW4(block, context);
}

pub export fn b3SolveContacts_Convex(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3SolveContacts_ConvexW8(block, context);
    c.b3SolveContacts_ConvexW4(block, context);
}

pub export fn b3ApplyRestitution_Convex(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3ApplyRestitution_ConvexW8(block, context);
    c.b3ApplyRestitution_ConvexW4(block, context);
}

pub export fn b3StoreImpulses_Convex(block: c.b3SolverBlock, context: *c.b3StepContext, workerIndex: c_int) void {
    if (wide8(context)) return c.b3StoreImpulses_ConvexW8(block, context, workerIndex);
    c.b3StoreImpulses_ConvexW4(block, context, workerIndex);
}

pub export fn b3GetWideContactConstraintByteCount(simdWidth: c_int) c_int {
    if (has_width_8 and simdWidth == 8) return c.b3GetWideContactConstraintByteCountW8();
    return c.b3GetWideContactConstraintByteCountW4();
}

pub export fn b3PrepareContacts_MeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3PrepareContacts_MeshWideW8(block, context);
    c.b3PrepareContacts_MeshWideW4(block, context);
}

pub export fn b3WarmStartContacts_MeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3WarmStartContacts_MeshWideW8(block, context);
    c.b3WarmStartContacts_MeshWideW4(block, context);
}

pub export fn b3PushContacts_MeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3PushContacts_MeshWideW8(block, context);
    c.b3PushContacts_MeshWideW4(block, context);
}

pub export fn b3SolveContacts_MeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3SolveContacts_MeshWideW8(block, context);
    c.b3SolveContacts_MeshWideW4(block, context);
}

pub export fn b3ApplyRestitution_MeshWide(block: c.b3SolverBlock, context: *c.b3StepContext) void {
    if (wide8(context)) return c.b3ApplyRestitution_MeshWideW8(block, context);
    c.b3ApplyRestitution_MeshWideW4(block, context);
}

pub export fn b3StoreImpulses_MeshWide(block: c.b3SolverBlock, context: *c.b3StepContext, workerIndex: c_int) void {
    if (wide8(context)) return c.b3StoreImpulses_MeshWideW8(block, context, workerIndex);
    c.b3StoreImpulses_MeshWideW4(block, context, workerIndex);
}

pub export fn b3GetWideMeshConstraintByteCount(simdWidth: c_int) c_int {
    if (has_width_8 and simdWidth == 8) return c.b3GetWideMeshConstraintByteCountW8();
    return c.b3GetWideMeshConstraintByteCountW4();
}

pub export fn b3GetWideMeshManifoldByteCount(simdWidth: c_int) c_int {
    if (has_width_8 and simdWidth == 8) return c.b3GetWideMeshManifoldByteCountW8();
    return c.b3GetWideMeshManifoldByteCountW4();
}
