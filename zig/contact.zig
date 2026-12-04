//! Port of src/contact.c.
//!
//! Contacts and determinism
//! A deterministic simulation requires contacts to exist in the same order in b3Island no matter the thread count.
//! The order must reproduce from run to run. This is necessary because the Gauss-Seidel constraint solver is order dependent.
//!
//! Creation:
//! - Contacts are created using results from the broad-phase pair update
//! - These results are ordered according to the order of the broad-phase move array
//! - The move array is ordered according to the shape creation order using a bitset.
//! - The island/shape/body order is determined by creation order
//! - Logically contacts are only created for awake bodies, so they are immediately added to the awake contact array (serially)
//!
//! Island linking:
//! - The awake contact array is built from the body-contact graph for all awake bodies in awake islands.
//! - Awake contacts are solved in parallel and they generate contact state changes.
//! - These state changes may link islands together using union find.
//! - The state changes are ordered using a bit array that encompasses all contacts
//! - As long as contacts are created in deterministic order, island link order is deterministic.
//! - This keeps the order of contacts in islands deterministic
//!
//! Manifold functions should compute important results in local space to improve precision. However, this
//! interface function takes two world transforms instead of a relative transform for these reasons:
//!
//! First:
//! The anchors need to be computed relative to the shape origin in world space. This is necessary so the
//! solver does not need to access static body transforms. Not even in constraint preparation. This approach
//! has world space vectors yet retains precision.
//!
//! Second:
//! b3ManifoldPoint::point is very useful for debugging and it is in world space.
//!
//! Third:
//! The user may call the manifold functions directly and they should be easy to use and have easy to use
//! results.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

/// shape.h b3GetShapeMaterials (translate-c drops the C's const cast): a single material
/// shape presents its inline material as a one element array.
fn shapeMaterials(shape: *const c.b3Shape) [*]const c.b3SurfaceMaterial {
    return if (shape.materials != null) shape.materials else @ptrCast(&shape.material);
}

/// The contact's live manifolds; the pointer is NULL while the count is 0.
fn manifolds(contact: *c.b3Contact) []c.b3Manifold {
    return if (contact.manifoldCount > 0) contact.manifolds[0..@intCast(contact.manifoldCount)] else &.{};
}

fn getContactFullId(world: *c.b3World, contactId: c.b3ContactId) *c.b3Contact {
    const id = contactId.index1 - 1;
    const contact = array.get(&world.contacts, id);
    base.assert(contact.contactId == id and contact.generation == contactId.generation);
    return contact;
}

pub export fn b3Contact_GetData(contactId: c.b3ContactId) c.b3ContactData {
    const world: *c.b3World = c.b3GetWorld(contactId.world0);
    const contact = getContactFullId(world, contactId);

    const shapeA = array.get(&world.shapes, contact.shapeIdA);
    const shapeB = array.get(&world.shapes, contact.shapeIdB);

    var data: c.b3ContactData = .{};
    data.contactId = contactId;
    data.shapeIdA = .{
        .index1 = shapeA.id + 1,
        .world0 = contactId.world0,
        .generation = shapeA.generation,
    };
    data.shapeIdB = .{
        .index1 = shapeB.id + 1,
        .world0 = contactId.world0,
        .generation = shapeB.generation,
    };

    if (contact.manifoldCount > 0) {
        data.manifolds = contact.manifolds;
        data.manifoldCount = contact.manifoldCount;
    } else {
        data.manifolds = null;
        data.manifoldCount = 0;
    }

    return data;
}

const Register = struct {
    supported: bool = false,
    primary: bool = false,
};

const type_count = c.b3_shapeTypeCount;
var registers: [type_count][type_count]Register = @splat(@splat(.{}));
var initialized = false;

fn addType(type1: c.b3ShapeType, type2: c.b3ShapeType) void {
    base.assert(0 <= type1 and type1 < type_count);
    base.assert(0 <= type2 and type2 < type_count);

    registers[type1][type2].supported = true;
    registers[type1][type2].primary = true;

    if (type1 != type2) {
        registers[type2][type1].supported = true;
        registers[type2][type1].primary = false;
    }
}

pub export fn b3InitializeContactRegisters() void {
    if (initialized == false) {
        addType(c.b3_sphereShape, c.b3_sphereShape);
        addType(c.b3_capsuleShape, c.b3_sphereShape);
        addType(c.b3_capsuleShape, c.b3_capsuleShape);
        addType(c.b3_compoundShape, c.b3_sphereShape);
        addType(c.b3_compoundShape, c.b3_capsuleShape);
        addType(c.b3_compoundShape, c.b3_hullShape);
        addType(c.b3_hullShape, c.b3_sphereShape);
        addType(c.b3_hullShape, c.b3_capsuleShape);
        addType(c.b3_hullShape, c.b3_hullShape);
        addType(c.b3_meshShape, c.b3_sphereShape);
        addType(c.b3_meshShape, c.b3_capsuleShape);
        addType(c.b3_meshShape, c.b3_hullShape);
        addType(c.b3_heightShape, c.b3_sphereShape);
        addType(c.b3_heightShape, c.b3_capsuleShape);
        addType(c.b3_heightShape, c.b3_hullShape);
        initialized = true;
    }
}

pub export fn b3ResizeContactManifolds(world: *c.b3World, contact: *c.b3Contact, count: c_int) void {
    base.assert(0 <= count and count <= c.B3_MAX_MANIFOLDS);

    const oldCount = contact.manifoldCount;
    if (oldCount != count) {
        // Zeroed by the allocator.
        c.b3FreeManifolds(world, contact.manifolds, oldCount);
        contact.manifolds = c.b3AllocateManifolds(world, count);
        contact.manifoldCount = count;
    } else if (count > 0) {
        @memset(std.mem.sliceAsBytes(manifolds(contact)), 0);
    }
}

pub export fn b3UpdateRecycledManifolds(contact: *c.b3Contact, bodySimA: *const c.b3BodySim, bodySimB: *const c.b3BodySim) void {
    const dqA = c.b3MulQuat(bodySimA.transform.q, c.b3Conjugate(contact.cachedRotationA));
    const dqB = c.b3MulQuat(bodySimB.transform.q, c.b3Conjugate(contact.cachedRotationB));
    const matrixA = c.b3MakeMatrixFromQuat(dqA);
    const matrixB = c.b3MakeMatrixFromQuat(dqB);

    // Minimize round-off.
    const dc = c.b3SubPos(bodySimB.center, bodySimA.center);

    for (manifolds(contact)) |*manifold| {
        const normal = manifold.normal;

        const pointCount: usize = @intCast(manifold.pointCount);
        for (manifold.points[0..pointCount]) |*mp| {
            // Keep anchors but update separation, same as sub-stepping. This eliminates jitter.
            const rA = c.b3MulMV(matrixA, mp.anchorA);
            const rB = c.b3MulMV(matrixB, mp.anchorB);
            const dp = c.b3Add(dc, c.b3Sub(rB, rA));
            mp.separation = mp.baseSeparation + c.b3Dot(dp, normal);
            mp.normalVelocity = 0.0;
            mp.persisted = true;
        }
    }
}

/// An encoded body sim index: awake sims count up from 0, static sims down from -2.
fn decodeSim(encoded: c_int, awakeSims: [*c]const c.b3BodySim, staticSims: [*c]const c.b3BodySim) [*c]const c.b3BodySim {
    return if (encoded >= 0) awakeSims + @as(usize, @intCast(encoded)) else staticSims + @as(usize, @intCast(-encoded - 2));
}

pub export fn b3PrepareRecycledContact(contact: *c.b3Contact, awakeSims: [*c]const c.b3BodySim, staticSims: [*c]const c.b3BodySim) void {
    if ((contact.flags & c.b3_simRecycled) == 0) {
        return;
    }

    // Contacts in the constraint graph only have awake and static bodies.
    const encodedA = contact.encodedBodySimA;
    const encodedB = contact.encodedBodySimB;
    base.assert(encodedA >= 0 or c.b3IsStaticSimIndex(encodedA));
    base.assert(encodedB >= 0 or c.b3IsStaticSimIndex(encodedB));
    const bodySimA = decodeSim(encodedA, awakeSims, staticSims);
    const bodySimB = decodeSim(encodedB, awakeSims, staticSims);

    b3UpdateRecycledManifolds(contact, bodySimA, bodySimB);
    contact.flags &= ~@as(u32, c.b3_simRecycled);
}

/// The radius rolling resistance acts at: spheres and capsules, else 0.
fn roundRadius(shape: *const c.b3Shape) f32 {
    return switch (shape.type) {
        c.b3_sphereShape => shape.unnamed_0.sphere.radius,
        c.b3_capsuleShape => shape.unnamed_0.capsule.radius,
        else => 0.0,
    };
}

pub export fn b3CreateContact(world: *c.b3World, shapeA: *c.b3Shape, shapeB: *c.b3Shape, childIndex: c_int) void {
    const typeA = shapeA.type;
    const typeB = shapeB.type;

    base.assert(0 <= typeA and typeA < type_count);
    base.assert(0 <= typeB and typeB < type_count);

    if (registers[typeA][typeB].supported == false) {
        // For example, no mesh vs mesh collision
        return;
    }

    if (registers[typeA][typeB].primary == false) {
        // flip order
        b3CreateContact(world, shapeB, shapeA, childIndex);
        return;
    }

    const bodyA = array.get(&world.bodies, shapeA.bodyId);
    const bodyB = array.get(&world.bodies, shapeB.bodyId);

    base.assert(bodyA.setIndex != c.b3_disabledSet and bodyB.setIndex != c.b3_disabledSet);
    base.assert(bodyA.setIndex != c.b3_staticSet or bodyB.setIndex != c.b3_staticSet);

    // Sleeping and non-touching contacts live in the disabled set.
    // Later if this set is found to be touching then the sleeping
    // islands will be linked and the contact moved to the merged island.
    // This is possible if a shape moves slightly then falls asleep.
    const setIndex: c_int = if (bodyA.setIndex == c.b3_awakeSet or bodyB.setIndex == c.b3_awakeSet) c.b3_awakeSet else c.b3_disabledSet;

    const set = c.b3GetFixedSolverSet(world, setIndex);

    // Create contact key and contact
    const contactId = c.b3AllocId(&world.contactIdPool);
    if (contactId == world.contacts.count) {
        array.push(&world.contacts, .{});
    }

    const shapeIdA = shapeA.id;
    const shapeIdB = shapeB.id;

    const contact = array.get(&world.contacts, contactId);
    const generation = contact.generation;
    contact.* = .{};
    contact.contactId = contactId;
    contact.generation = generation +% 1;
    contact.setIndex = setIndex;
    contact.colorIndex = c.B3_NULL_INDEX;
    contact.localIndex = set.*.contactIndices.count;
    contact.islandId = c.B3_NULL_INDEX;
    contact.islandIndex = c.B3_NULL_INDEX;
    contact.shapeIdA = shapeIdA;
    contact.shapeIdB = shapeIdB;
    contact.childIndex = childIndex;
    contact.encodedBodySimA = c.b3EncodeBodySimIndex(bodyA);
    contact.encodedBodySimB = c.b3EncodeBodySimIndex(bodyB);

    if (shapeA.type == c.b3_meshShape or shapeA.type == c.b3_heightShape) {
        contact.flags |= c.b3_simMeshContact;
    } else if (shapeA.type == c.b3_compoundShape) {
        const child = c.b3GetCompoundChild(shapeA.unnamed_0.compound, childIndex);
        if (child.type == c.b3_meshShape) {
            contact.flags |= c.b3_simMeshContact;
        }
    }

    // todo impose these restrictions to make life easier
    base.assert(shapeB.type == c.b3_sphereShape or shapeB.type == c.b3_capsuleShape or shapeB.type == c.b3_hullShape);

    // Is either body static?
    // Note: it is possible to have a dynamic mesh collide with a static convex shape. Maybe I should disallow this.
    if (bodyA.type == c.b3_staticBody or bodyB.type == c.b3_staticBody) {
        contact.flags |= c.b3_contactStaticFlag;
    }

    base.assert(shapeA.sensorIndex == c.B3_NULL_INDEX and shapeB.sensorIndex == c.B3_NULL_INDEX);

    if ((shapeA.flags & c.b3_enableContactEvents) != 0 or (shapeB.flags & c.b3_enableContactEvents) != 0) {
        contact.flags |= c.b3_contactEnableContactEvents;
    }

    if ((shapeA.flags & c.b3_enableSpeculative) != 0 and (shapeB.flags & c.b3_enableSpeculative) != 0) {
        contact.flags |= c.b3_enableSpeculativePoints;
    }

    // Disabling speculative collision also disables recycling.
    if ((bodyA.flags & c.b3_enableContactRecycling) != 0 and (bodyB.flags & c.b3_enableContactRecycling) != 0 and
        (contact.flags & c.b3_enableSpeculativePoints) != 0)
    {
        contact.flags |= c.b3_contactRecycleFlag;
    }

    // Connect to body A
    {
        contact.edges[0].bodyId = shapeA.bodyId;
        contact.edges[0].prevKey = c.B3_NULL_INDEX;
        contact.edges[0].nextKey = bodyA.headContactKey;

        const keyA = (contactId << 1) | 0;
        const headContactKey = bodyA.headContactKey;
        if (headContactKey != c.B3_NULL_INDEX) {
            const headContact = array.get(&world.contacts, headContactKey >> 1);
            headContact.edges[@intCast(headContactKey & 1)].prevKey = keyA;
        }
        bodyA.headContactKey = keyA;
        bodyA.contactCount += 1;
    }

    // Connect to body B
    {
        contact.edges[1].bodyId = shapeB.bodyId;
        contact.edges[1].prevKey = c.B3_NULL_INDEX;
        contact.edges[1].nextKey = bodyB.headContactKey;

        const keyB = (contactId << 1) | 1;
        const headContactKey = bodyB.headContactKey;
        if (bodyB.headContactKey != c.B3_NULL_INDEX) {
            const headContact = array.get(&world.contacts, headContactKey >> 1);
            headContact.edges[@intCast(headContactKey & 1)].prevKey = keyB;
        }
        bodyB.headContactKey = keyB;
        bodyB.contactCount += 1;
    }

    // Add to pair set for fast lookup
    const pairKey = c.b3ShapePairKey(shapeIdA, shapeIdB, childIndex);
    _ = c.b3AddKey(&world.broadPhase.pairSet, pairKey);

    // Contacts are created as non-touching. Later if they are found to be touching
    // they will link islands and be moved into the constraint graph.
    array.push(&set.*.contactIndices, contactId);

    const radiusA = roundRadius(shapeA);
    const radiusB = roundRadius(shapeB);

    const maxRadius = c.b3MaxFloat(radiusA, radiusB);

    // Assuming the rolling resistance doesn't change
    contact.rollingResistance =
        c.b3MaxFloat(shapeMaterials(shapeA)[0].rollingResistance, shapeMaterials(shapeB)[0].rollingResistance) *
        maxRadius;

    if ((shapeA.flags & c.b3_enablePreSolveEvents) != 0 or (shapeB.flags & c.b3_enablePreSolveEvents) != 0) {
        contact.flags |= c.b3_simEnablePreSolveEvents;
    }
}

/// Unhooks one edge of a contact from its body's doubly linked contact list.
fn unlinkEdge(world: *c.b3World, body: *c.b3Body, edge: *const c.b3ContactEdge, edgeKey: c_int) void {
    if (edge.prevKey != c.B3_NULL_INDEX) {
        const prevContact = array.get(&world.contacts, edge.prevKey >> 1);
        const prevEdge = &prevContact.edges[@intCast(edge.prevKey & 1)];
        prevEdge.nextKey = edge.nextKey;
    }

    if (edge.nextKey != c.B3_NULL_INDEX) {
        const nextContact = array.get(&world.contacts, edge.nextKey >> 1);
        const nextEdge = &nextContact.edges[@intCast(edge.nextKey & 1)];
        nextEdge.prevKey = edge.prevKey;
    }

    if (body.headContactKey == edgeKey) {
        body.headContactKey = edge.nextKey;
    }

    body.contactCount -= 1;
}

/// A contact is destroyed when:
/// - broad-phase proxies stop overlapping
/// - a body is destroyed
/// - a body is disabled
/// - a body changes type from dynamic to kinematic or static
/// - a shape is destroyed
/// - contact filtering is modified
pub export fn b3DestroyContact(world: *c.b3World, contact: *c.b3Contact, wakeBodies: bool) void {
    // Remove pair from set
    const pairKey = c.b3ShapePairKey(contact.shapeIdA, contact.shapeIdB, contact.childIndex);
    _ = c.b3RemoveKey(&world.broadPhase.pairSet, pairKey);

    b3ResizeContactManifolds(world, contact, 0);

    const edgeA = &contact.edges[0];
    const edgeB = &contact.edges[1];

    const bodyIdA = edgeA.bodyId;
    const bodyIdB = edgeB.bodyId;
    const bodyA = array.get(&world.bodies, bodyIdA);
    const bodyB = array.get(&world.bodies, bodyIdB);

    const flags = contact.flags;
    const touching = (flags & c.b3_contactTouchingFlag) != 0;

    // End touch event
    if (touching and (flags & c.b3_contactEnableContactEvents) != 0) {
        const worldId = world.worldId;
        const shapeA = array.get(&world.shapes, contact.shapeIdA);
        const shapeB = array.get(&world.shapes, contact.shapeIdB);

        array.push(&world.contactEndEvents[@intCast(world.endEventArrayIndex)], .{
            .shapeIdA = .{ .index1 = shapeA.id + 1, .world0 = worldId, .generation = shapeA.generation },
            .shapeIdB = .{ .index1 = shapeB.id + 1, .world0 = worldId, .generation = shapeB.generation },
            .contactId = .{
                .index1 = contact.contactId + 1,
                .world0 = world.worldId,
                .padding = 0,
                .generation = contact.generation,
            },
        });
    }

    const contactId = contact.contactId;

    // Remove from body A
    unlinkEdge(world, bodyA, edgeA, (contactId << 1) | 0);

    // Remove from body B
    unlinkEdge(world, bodyB, edgeB, (contactId << 1) | 1);

    if ((contact.flags & c.b3_simMeshContact) != 0) {
        array.destroy(&contact.unnamed_0.meshContact.triangleCache);
    }

    // Remove contact from the array that owns it
    if (contact.islandId != c.B3_NULL_INDEX) {
        c.b3UnlinkContact(world, contact);
    }

    if (contact.colorIndex != c.B3_NULL_INDEX) {
        // contact is an active constraint
        base.assert(contact.setIndex == c.b3_awakeSet);
        const meshContact = (contact.flags & c.b3_simMeshContact) != 0;
        c.b3RemoveContactFromGraph(world, bodyIdA, bodyIdB, contact.colorIndex, contact.localIndex, meshContact);
    } else {
        // contact is non-touching or is sleeping or is a sensor
        base.assert(contact.setIndex != c.b3_awakeSet or (contact.flags & c.b3_contactTouchingFlag) == 0);
        const set = c.b3GetSolverSet(world, contact.setIndex);

        const localIndex = contact.localIndex;
        const movedIndex = array.removeSwap(&set.*.contactIndices, localIndex);
        if (movedIndex != c.B3_NULL_INDEX) {
            const movedContactIndex = set.*.contactIndices.data[@intCast(localIndex)];
            const movedContact = array.get(&world.contacts, movedContactIndex);
            movedContact.localIndex = localIndex;
        }
    }

    // Free contact and id (preserve generation)
    contact.contactId = c.B3_NULL_INDEX;
    contact.setIndex = c.B3_NULL_INDEX;
    contact.colorIndex = c.B3_NULL_INDEX;
    contact.localIndex = c.B3_NULL_INDEX;
    c.b3FreeId(&world.contactIdPool, contactId);

    if (wakeBodies and touching) {
        _ = c.b3WakeBody(world, bodyA);
        _ = c.b3WakeBody(world, bodyB);
    }
}

fn computeConvexManifold(world: *c.b3World, workerIndex: c_int, contact: *c.b3Contact, shapeA: *const c.b3Shape, xfA: *const c.b3WorldTransform, shapeB: *const c.b3Shape, xfB: *const c.b3WorldTransform, parentArena: *const c.b3Arena) bool {
    // Local copy so the allocations are released on return
    var arena = parentArena.*;

    const typeA = shapeA.type;
    const typeB = shapeB.type;

    const cache = &contact.unnamed_0.convexContact.cache;

    const pointCapacity = c.B3_MAX_MANIFOLD_POINTS;
    const pointBuffer: [*c]c.b3LocalManifoldPoint = @ptrCast(@alignCast(c.b3Bump(&arena, pointCapacity * @sizeOf(c.b3LocalManifoldPoint))));

    var geomManifold: c.b3LocalManifold = .{};
    geomManifold.points = pointBuffer;

    const transformBtoA = c.b3InvMulWorldTransforms(xfA.*, xfB.*);

    const a = &shapeA.unnamed_0;
    const b = &shapeB.unnamed_0;
    if (typeA == c.b3_sphereShape) {
        base.assert(typeB == c.b3_sphereShape);
        c.b3CollideSpheres(&geomManifold, pointCapacity, &a.sphere, &b.sphere, transformBtoA);
    } else if (typeA == c.b3_capsuleShape) {
        if (typeB == c.b3_sphereShape) {
            c.b3CollideCapsuleAndSphere(&geomManifold, pointCapacity, &a.capsule, &b.sphere, transformBtoA);
        } else {
            base.assert(typeB == c.b3_capsuleShape);
            c.b3CollideCapsules(&geomManifold, pointCapacity, &a.capsule, &b.capsule, transformBtoA);
        }
    } else {
        base.assert(typeA == c.b3_hullShape);

        if (typeB == c.b3_sphereShape) {
            c.b3CollideHullAndSphere(&geomManifold, pointCapacity, a.hull, &b.sphere, transformBtoA, &cache.simplexCache);
        } else if (typeB == c.b3_capsuleShape) {
            c.b3CollideHullAndCapsule(&geomManifold, pointCapacity, a.hull, &b.capsule, transformBtoA, &cache.simplexCache);
        } else {
            base.assert(typeB == c.b3_hullShape);
            c.b3CollideHullsAtWidth(&geomManifold, pointCapacity, a.hull, b.hull, transformBtoA, &cache.satCache, world.simdWidth);
            const taskContext = array.get(&world.taskContexts, workerIndex);
            taskContext.satCallCount += 1;
            taskContext.satCacheHitCount += cache.satCache.hit;
        }
    }

    if (geomManifold.pointCount == 0) {
        // Avoid the call in the common case of no manifold. This path is hot for non-touching contacts.
        if (contact.manifoldCount > 0) {
            b3ResizeContactManifolds(world, contact, 0);
        }
        return false;
    }

    var oldPoints: [c.B3_MAX_MANIFOLD_POINTS]c.b3ManifoldPoint = undefined;
    var oldCount: usize = 0;

    base.assert(contact.manifoldCount <= 1);
    if (contact.manifoldCount == 0) {
        b3ResizeContactManifolds(world, contact, 1);
    } else {
        const oldManifold = &manifolds(contact)[0];
        oldCount = @intCast(oldManifold.pointCount);
        @memcpy(oldPoints[0..oldCount], oldManifold.points[0..oldCount]);
    }

    const manifold = &manifolds(contact)[0];
    base.assert(0 < geomManifold.pointCount and geomManifold.pointCount <= c.B3_MAX_MANIFOLD_POINTS);
    manifold.pointCount = geomManifold.pointCount;
    const pointCount: usize = @intCast(geomManifold.pointCount);

    const matrixA = c.b3MakeMatrixFromQuat(xfA.q);
    manifold.normal = c.b3MulMV(matrixA, geomManifold.normal);

    // Store point data in contact
    for (geomManifold.points[0..pointCount], manifold.points[0..pointCount]) |*source, *target| {
        // Contact points are computed in frame A
        target.anchorA = c.b3MulMV(matrixA, source.point);
        target.anchorB = c.b3Add(target.anchorA, c.b3SubPos(xfA.p, xfB.p));
        target.separation = source.separation;
        target.featureId = c.b3MakeFeatureId(source.pair);
        target.triangleIndex = c.B3_NULL_INDEX;
        target.triangleFeature = c.b3_featureNone;
        target.meshFlags = 0;
        target.normalVelocity = 0.0;
    }

    // Copy impulses from old points
    for (manifold.points[0..pointCount]) |*pt2| {
        pt2.totalNormalImpulse = 0.0;
        pt2.persisted = false;

        for (oldPoints[0..oldCount]) |*pt1| {
            if (pt2.featureId == pt1.featureId) {
                pt2.normalImpulse = pt1.normalImpulse;
                pt2.persisted = true;

                // claimed
                pt1.featureId = std.math.maxInt(u32);

                break;
            }
        }

        if (pt2.persisted == false) {
            pt2.normalImpulse = 0.0;
        }
    }

    return true;
}

/// Rolling resistance radius of a convex shape: a quarter of the inner radius for hulls.
fn rollingRadius(shape: *const c.b3Shape) f32 {
    return switch (shape.type) {
        c.b3_sphereShape => shape.unnamed_0.sphere.radius,
        c.b3_capsuleShape => shape.unnamed_0.capsule.radius,
        c.b3_hullShape => 0.25 * shape.unnamed_0.hull.*.innerRadius,
        else => 0.0,
    };
}

fn updateConvexContact(world: *c.b3World, workerIndex: c_int, contact: *c.b3Contact, shapeA: *c.b3Shape, xfA: *const c.b3WorldTransform, shapeB: *c.b3Shape, xfB: *const c.b3WorldTransform, flip: bool, arena: *const c.b3Arena) bool {
    // Compute new manifold
    const touching = computeConvexManifold(world, workerIndex, contact, shapeA, xfA, shapeB, xfB, arena);

    if (touching == false) {
        base.assert(contact.manifolds == null and contact.manifoldCount == 0);
        return false;
    }

    base.assert(contact.manifoldCount == 1);

    if (flip) {
        // Not flipping the feature ids because they just need to match and flipping is consistent.
        const manifold = &manifolds(contact)[0];
        manifold.normal = c.b3Neg(manifold.normal);
        for (manifold.points[0..@intCast(manifold.pointCount)]) |*mp| {
            std.mem.swap(c.b3Vec3, &mp.anchorA, &mp.anchorB);
        }
    }

    const materialA = shapeMaterials(shapeA);
    const materialB = shapeMaterials(shapeB);

    // Keep these updated in case the values on the shapes are modified
    contact.friction =
        world.frictionCallback.?(materialA[0].friction, materialA[0].userMaterialId, materialB[0].friction, materialB[0].userMaterialId);
    contact.restitution = world.restitutionCallback.?(materialA[0].restitution, materialA[0].userMaterialId, materialB[0].restitution, materialB[0].userMaterialId);

    if (materialA[0].rollingResistance > 0.0 or materialB[0].rollingResistance > 0.0) {
        const radiusA = rollingRadius(shapeA);
        const radiusB = rollingRadius(shapeB);

        const maxRadius = c.b3MaxFloat(radiusA, radiusB);
        contact.rollingResistance = c.b3MaxFloat(materialA[0].rollingResistance, materialB[0].rollingResistance) * maxRadius;
    } else {
        contact.rollingResistance = 0.0;
    }

    const tangentVelocityA = c.b3RotateVector(xfA.q, materialA[0].tangentVelocity);
    const tangentVelocityB = c.b3RotateVector(xfB.q, materialB[0].tangentVelocity);
    contact.tangentVelocity = c.b3Sub(tangentVelocityA, tangentVelocityB);

    if (world.preSolveFcn != null and (contact.flags & c.b3_simEnablePreSolveEvents) != 0) {
        const shapeIdA: c.b3ShapeId = .{ .index1 = shapeA.id + 1, .world0 = world.worldId, .generation = shapeA.generation };
        const shapeIdB: c.b3ShapeId = .{ .index1 = shapeB.id + 1, .world0 = world.worldId, .generation = shapeB.generation };

        // this call assumes thread safety
        const manifold = &manifolds(contact)[0];
        const point = c.b3OffsetPos(xfA.p, manifold.points[0].anchorA);
        const normal = manifold.normal;
        if (world.preSolveFcn.?(shapeIdA, shapeIdB, point, normal, world.preSolveContext) == false) {
            // disable contact
            b3ResizeContactManifolds(world, contact, 0);

            // Invalidate recycling cache.
            contact.flags &= ~@as(u32, c.b3_relativeTransformValid);
            return false;
        }
    }

    setHitEventFlag(contact, true, shapeA, shapeB);

    return true;
}

/// b3_simEnableHitEvent while touching and either shape asks for hit events.
fn setHitEventFlag(contact: *c.b3Contact, touching: bool, shapeA: *const c.b3Shape, shapeB: *const c.b3Shape) void {
    if (touching and ((shapeA.flags & c.b3_enableHitEvents) != 0 or (shapeB.flags & c.b3_enableHitEvents) != 0)) {
        contact.flags |= c.b3_simEnableHitEvent;
    } else {
        contact.flags &= ~@as(u32, c.b3_simEnableHitEvent);
    }
}

/// Update the contact manifold and touching status.
/// Note: do not assume the shape AABBs are overlapping or are valid.
/// The transforms and the arena are passed by pointer through the narrow phase. Passing these 24-28 byte structs by
/// value puts them on the stack and the compiler's piecewise copy caused store forwarding stalls. Pass the
/// caller's pointers down rather than pointers to recently written locals.
pub export fn b3UpdateContact(world: *c.b3World, workerIndex: c_int, contact: *c.b3Contact, shapeA: *c.b3Shape, localCenterA: c.b3Vec3, transformA: *const c.b3WorldTransform, shapeB: *c.b3Shape, localCenterB: c.b3Vec3, transformB: *const c.b3WorldTransform, isFast: bool, arena: *const c.b3Arena) bool {
    const xfA = transformA.*;
    const xfB = transformB.*;

    var touching: bool = undefined;

    base.assert(shapeB.type != c.b3_compoundShape);

    if (shapeA.type == c.b3_compoundShape) {
        const childIndex = contact.childIndex;
        const child = c.b3GetCompoundChild(shapeA.unnamed_0.compound, childIndex);

        // Temporary child shape to match existing function signatures
        var childShapeA = shapeA.*;

        childShapeA.type = child.type;

        // Handle child material for non-meshes.
        if (child.type != c.b3_meshShape) {
            base.assert(0 <= child.materialIndices[0] and child.materialIndices[0] < shapeA.materialCount);
            const parentMaterials = shapeMaterials(shapeA);
            childShapeA.material = parentMaterials[child.materialIndices[0]];
            childShapeA.materials = null;
            childShapeA.materialCount = 1;
        }

        if (child.type == c.b3_capsuleShape) {
            childShapeA.unnamed_0.capsule = child.unnamed_0.capsule;
            if (shapeB.type == c.b3_hullShape) {
                // Flip
                touching = updateConvexContact(world, workerIndex, contact, shapeB, transformB, &childShapeA, transformA, true, arena);
            } else {
                touching = updateConvexContact(world, workerIndex, contact, &childShapeA, transformA, shapeB, transformB, false, arena);
            }
        } else if (child.type == c.b3_hullShape) {
            childShapeA.unnamed_0.hull = child.unnamed_0.hull;
            const xfChild = c.b3MulWorldTransforms(xfA, child.transform);
            touching = updateConvexContact(world, workerIndex, contact, &childShapeA, &xfChild, shapeB, transformB, false, arena);
        } else if (child.type == c.b3_meshShape) {
            childShapeA.unnamed_0.mesh = child.unnamed_0.mesh;
            const xfChild = c.b3MulWorldTransforms(xfA, child.transform);

            touching = c.b3ComputeMeshManifolds(world, workerIndex, contact, &childShapeA, child.materialIndices, &xfChild, shapeB, transformB, isFast, arena);

            setHitEventFlag(contact, touching, shapeA, shapeB);

            base.assert((touching == true and contact.manifoldCount > 0) or
                (touching == false and contact.manifoldCount == 0));
        } else {
            base.assert(child.type == c.b3_sphereShape);

            childShapeA.unnamed_0.sphere = child.unnamed_0.sphere;
            if (shapeB.type == c.b3_capsuleShape or shapeB.type == c.b3_hullShape) {
                // Flip
                touching = updateConvexContact(world, workerIndex, contact, shapeB, transformB, &childShapeA, transformA, true, arena);
            } else {
                touching = updateConvexContact(world, workerIndex, contact, &childShapeA, transformA, shapeB, transformB, false, arena);
            }
        }

        // The anchor is relative to the child origin but oriented in world space.
        // Offset the anchor to be relative to the compound origin.
        const offset = c.b3RotateVector(xfA.q, child.transform.p);
        for (manifolds(contact)) |*manifold| {
            for (manifold.points[0..@intCast(manifold.pointCount)]) |*mp| {
                mp.anchorA = c.b3Add(mp.anchorA, offset);
            }
        }
    } else if (shapeA.type == c.b3_meshShape or shapeA.type == c.b3_heightShape) {
        // Does this contact touch a mesh or height-field?

        // Compute mesh manifolds
        touching = c.b3ComputeMeshManifolds(world, workerIndex, contact, shapeA, null, transformA, shapeB, transformB, isFast, arena);

        setHitEventFlag(contact, touching, shapeA, shapeB);

        base.assert((touching == true and contact.manifoldCount > 0) or (touching == false and contact.manifoldCount == 0));
    } else {
        // Convex-vs-convex
        touching = updateConvexContact(world, workerIndex, contact, shapeA, transformA, shapeB, transformB, false, arena);
    }

    if (touching) {
        const centerA = c.b3RotateVector(xfA.q, localCenterA);
        const centerB = c.b3RotateVector(xfB.q, localCenterB);

        // Adjust anchors to be relative to center of mass
        for (manifolds(contact)) |*manifold| {
            for (manifold.points[0..@intCast(manifold.pointCount)]) |*mp| {
                mp.anchorA = c.b3Sub(mp.anchorA, centerA);
                mp.anchorB = c.b3Sub(mp.anchorB, centerB);
            }
        }

        contact.flags |= c.b3_simTouchingFlag;
    } else {
        contact.flags &= ~@as(u32, c.b3_simTouchingFlag);
    }

    return touching;
}
