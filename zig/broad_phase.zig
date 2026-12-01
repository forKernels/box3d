//! Port of src/broad_phase.c. The pair finder collides the dynamic tree
//! against itself (moved sibling subtrees) and against the static and
//! kinematic trees (breadth-first seeds), batches candidates, culls existing
//! pairs and creates contacts in sorted key order. Tracy zones are not
//! ported: they compile to nothing without BOX3D_PROFILE.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

const AABB = c.b3AABB;
const Node = c.b3TreeNode;
const World = c.b3World;

const tree_stack_size = c.B3_TREE_STACK_SIZE;
const moved_node: u32 = 1 << 30; // B3_MOVED_NODE
const root_node = 0; // B3_ROOT_NODE

const candidate_batch = 32; // B3_CANDIDATE_BATCH
const cross_seed_count = 64; // B3_CROSS_SEED_COUNT
comptime {
    std.debug.assert((cross_seed_count & (cross_seed_count - 1)) == 0); // must be power of 2
}

/// B3_PROXY_TYPE( KEY )
fn proxyTypeOf(key: c_int) c.b3BodyType {
    return @intCast(key & 3);
}

/// B3_PROXY_ID( KEY )
fn proxyIdOf(key: c_int) c_int {
    return key >> 2;
}

/// B3_PROXY_KEY( ID, TYPE )
fn makeProxyKey(id: c_int, @"type": c.b3BodyType) c_int {
    return (id << 2) | @as(c_int, @intCast(@"type"));
}

// simd_sse2.h's b3AABBV, b3LoadAABBV and b3OverlapAABBV: translate-c leaves
// b3LoadAABBV an extern with no definition. Lane 3 is padding and masked off.
const V4 = @Vector(4, f32);
const AABBV = struct { lower: V4, upper: V4 };

/// lower = {lx, ly, lz, ux}, upper = {ux, uy, uz, uz}: two unaligned loads inside the box.
inline fn loadAABBV(aabb: *const AABB) AABBV {
    const f: [*]const f32 = @ptrCast(aabb);
    const v1: V4 = f[2..6].*;
    return .{ .lower = f[0..4].*, .upper = @shuffle(f32, v1, undefined, [4]i32{ 1, 2, 3, 3 }) };
}

/// _mm_movemask_ps( test ) & 0x7 ) == 0x7
inline fn overlapAABBV(a: AABBV, b: AABBV) bool {
    const lo: u4 = @bitCast(a.lower <= b.upper);
    const hi: u4 = @bitCast(b.lower <= a.upper);
    return (lo & hi & 7) == 7;
}

inline fn overlapNode(av: AABBV, node: *const Node) bool {
    return overlapAABBV(av, loadAABBV(&node.aabb));
}

inline fn overlapV(a: *const AABB, b: *const AABB) bool {
    return overlapAABBV(loadAABBV(a), loadAABBV(b));
}

/// b3Prefetch: __builtin_prefetch( addr, 0, 3 ) / _mm_prefetch( addr, _MM_HINT_T0 )
inline fn prefetch(address: *const anyopaque) void {
    @prefetch(address, .{ .rw = .read, .locality = 3, .cache = .data });
}

pub export fn b3CreateBroadPhase(bp: *c.b3BroadPhase, capacity: *const c.b3Capacity) void {
    comptime std.debug.assert(c.b3_bodyTypeCount == 3); // must be three body types

    bp.pairSet = c.b3CreateSet(c.b3MaxInt(32, 2 * capacity.contactCount));

    const staticCapacity = c.b3MaxInt(16, capacity.staticShapeCount);
    bp.trees[c.b3_staticBody] = c.b3DynamicTree_Create(staticCapacity);

    const kinematicCapacity = 16;
    bp.trees[c.b3_kinematicBody] = c.b3DynamicTree_Create(kinematicCapacity);

    const dynamicCapacity = c.b3MaxInt(16, capacity.dynamicShapeCount);
    bp.trees[c.b3_dynamicBody] = c.b3DynamicTree_Create(dynamicCapacity);

    bp.movedSiblings = null;
    bp.crossContext = null;
}

pub export fn b3DestroyBroadPhase(bp: *c.b3BroadPhase) void {
    for (&bp.trees) |*tree| {
        c.b3DynamicTree_Destroy(tree);
    }

    c.b3DestroySet(&bp.pairSet);

    bp.* = std.mem.zeroes(c.b3BroadPhase);
}

pub export fn b3BroadPhase_CreateProxy(bp: *c.b3BroadPhase, proxyType: c.b3BodyType, aabb: AABB, categoryBits: u64, shapeIndex: c_int, forcePairCreation: bool) c_int {
    base.assert(0 <= proxyType and proxyType < c.b3_bodyTypeCount);

    const mark = (proxyType != c.b3_staticBody or forcePairCreation);

    const proxyId = c.b3CreateTreeProxyInternal(&bp.trees[proxyType], aabb, categoryBits, @bitCast(@as(i64, shapeIndex)), mark);
    const proxyKey = makeProxyKey(proxyId, proxyType);
    return proxyKey;
}

pub export fn b3BroadPhase_DestroyProxy(bp: *c.b3BroadPhase, proxyKey: c_int) void {
    const proxyType = proxyTypeOf(proxyKey);
    const proxyId = proxyIdOf(proxyKey);

    base.assert(0 <= proxyType and proxyType < c.b3_bodyTypeCount);
    c.b3DynamicTree_DestroyProxy(&bp.trees[proxyType], proxyId);
}

pub export fn b3BroadPhase_MoveProxy(bp: *c.b3BroadPhase, proxyKey: c_int, aabb: AABB) void {
    const proxyType = proxyTypeOf(proxyKey);
    const proxyId = proxyIdOf(proxyKey);

    const mark = true;
    c.b3DynamicTree_MoveProxyInternal(&bp.trees[proxyType], proxyId, aabb, mark);
}

// Gather the sibling pairs with a moved node. This is done serially, it is cache friendly.
fn gatherMovedSiblings(tree: *const c.b3DynamicTree, pairIndices: [*]c_int) c_int {
    const nodes = tree.nodes;
    const nodeEnd = tree.nodeEnd;

    var count: c_int = 0;

    // Skip the root.
    var pair: c_int = 2;
    while (pair < nodeEnd) : (pair += 2) {
        const p: usize = @intCast(pair);
        // Push when either sibling moved.
        if (((nodes[p].flagIndex | nodes[p + 1].flagIndex) & moved_node) != 0) {
            pairIndices[@intCast(count)] = pair;
            count += 1;
        }
    }

    return count;
}

const CandidatePair = struct {
    shapeIdA: c_int,
    shapeIdB: c_int,
};

const PairContext = struct {
    world: *World,
    pairKeys: *c.b3DynamicArray_uint64_t,
    batch: [candidate_batch]CandidatePair = undefined,
    batchCount: c_int = 0,

    // Compound shapes are static only, so only the static cross pass can meet one. Elsewhere
    // this stays false and the batch never reads a shape type.
    checkCompounds: bool = false,
};

const NodePair = extern struct {
    a: Node,
    b: Node,
};

const IndexPair = struct {
    a: c_int,
    b: c_int,
};

inline fn prefetchHash(set: *c.b3HashSet, hash: u32) void {
    const capacity = set.capacity;
    const index = hash & (capacity - 1);
    prefetch(set.items + index);
}

// The shape pair gauntlet. Everything here is a property of the pair, not of a compound child,
// so a compound runs it once for the whole pair.
fn shouldCreatePair(world: *World, shapeIdA: c_int, shapeIdB: c_int) bool {
    const shapeA = array.get(&world.shapes, shapeIdA);
    const shapeB = array.get(&world.shapes, shapeIdB);

    const bodyIdA = shapeA.bodyId;
    const bodyIdB = shapeB.bodyId;

    // Are the shapes on the same body?
    if (bodyIdA == bodyIdB) {
        return false;
    }

    // Sensors are handled elsewhere
    if (shapeA.sensorIndex != c.B3_NULL_INDEX or shapeB.sensorIndex != c.B3_NULL_INDEX) {
        return false;
    }

    if (c.b3ShouldShapesCollide(shapeA.filter, shapeB.filter) == false) {
        return false;
    }

    // Does a joint override collision?
    const bodyA = array.get(&world.bodies, bodyIdA);
    const bodyB = array.get(&world.bodies, bodyIdB);
    if (c.b3ShouldBodiesCollide(world, bodyA, bodyB) == false) {
        return false;
    }

    // Custom user filter
    if ((shapeA.flags & c.b3_enableCustomFiltering) != 0 or (shapeB.flags & c.b3_enableCustomFiltering) != 0) {
        if (world.customFilterFcn) |customFilterFcn| {
            const idA: c.b3ShapeId = .{ .index1 = shapeIdA + 1, .world0 = world.worldId, .generation = shapeA.generation };
            const idB: c.b3ShapeId = .{ .index1 = shapeIdB + 1, .world0 = world.worldId, .generation = shapeB.generation };
            if (customFilterFcn(idA, idB, world.customFilterContext) == false) {
                return false;
            }
        }
    }

    return true;
}

const CompoundPairContext = struct {
    pairContext: *PairContext,
    pairSet: *c.b3HashSet,
    compoundShapeId: c_int,
    otherShapeId: c_int,
};

fn compoundChildCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    const compoundContext: *CompoundPairContext = @ptrCast(@alignCast(context.?));
    const childIndex: c_int = @bitCast(@as(u32, @truncate(userData)));

    const key = c.b3ShapePairKey(compoundContext.compoundShapeId, compoundContext.otherShapeId, childIndex);
    if (c.b3ContainsKey(compoundContext.pairSet, key) == false) {
        array.push(compoundContext.pairContext.pairKeys, key);
    }

    return true;
}

// One of the two shapes is a compound, so the pair becomes one pair per overlapping child. The
// child boxes live in the compound frame, so the other shape's box has to be demoted and pulled
// into that frame first.
fn emitCompoundPairs(context: *PairContext, compoundShapeId: c_int, otherShapeId: c_int) void {
    const world = context.world;

    const compoundShape = array.get(&world.shapes, compoundShapeId);
    const otherShape = array.get(&world.shapes, otherShapeId);

    const otherProxyKey = otherShape.proxyKey;
    base.assert(otherProxyKey != c.B3_NULL_INDEX);
    const otherAABB = c.b3DynamicTree_GetAABB(&world.broadPhase.trees[proxyTypeOf(otherProxyKey)], proxyIdOf(otherProxyKey));

    // Query bounds are float world space, so the demoted transform is the matching float frame
    const compoundTransform = c.b3ToRelativeTransform(c.b3GetBodyTransform(world, compoundShape.bodyId), c.b3Pos_zero);
    const localAABB = c.b3AABB_Transform(c.b3InvertTransform(compoundTransform), otherAABB);

    var compoundContext: CompoundPairContext = .{
        .pairContext = context,
        .pairSet = &world.broadPhase.pairSet,
        .compoundShapeId = compoundShapeId,
        .otherShapeId = otherShapeId,
    };

    const startCount = context.pairKeys.count;

    const view = c.b3GetCompoundTreeView(compoundShape.unnamed_0.compound);
    _ = c.b3TreeView_Query(&view, localAABB, std.math.maxInt(u64), false, compoundChildCallback, &compoundContext);

    if (context.pairKeys.count > startCount and shouldCreatePair(world, compoundShapeId, otherShapeId) == false) {
        array.resize(context.pairKeys, startCount);
    }
}

fn flushCandidatePairs(context: *PairContext) void {
    const world = context.world;
    const bp = &world.broadPhase;

    const count1: usize = @intCast(context.batchCount);
    context.batchCount = 0;

    var plain: [candidate_batch]CandidatePair = undefined;
    var plainCount: usize = 0;

    if (context.checkCompounds) {
        // A compound expands into one pair per child, so its key is not known yet and it cannot
        // ride the batched cull below.
        const shapes = world.shapes.data;
        for (context.batch[0..count1]) |candidate| {
            const compoundA = shapes[@intCast(candidate.shapeIdA)].type == c.b3_compoundShape;
            const compoundB = shapes[@intCast(candidate.shapeIdB)].type == c.b3_compoundShape;

            if (compoundA) {
                // Compound versus compound is not supported
                base.assert(compoundB == false);
                emitCompoundPairs(context, candidate.shapeIdA, candidate.shapeIdB);
            } else if (compoundB) {
                emitCompoundPairs(context, candidate.shapeIdB, candidate.shapeIdA);
            } else {
                plain[plainCount] = candidate;
                plainCount += 1;
            }
        }
    } else {
        @memcpy(plain[0..count1], context.batch[0..count1]);
        plainCount = count1;
    }

    // Prefetch hash set entries. Less than 1% gain in Box2D but the 3D shape is fatter.
    var keys: [candidate_batch]u64 = undefined;
    var hashes: [candidate_batch]u32 = undefined;
    for (0..plainCount) |i| {
        keys[i] = c.b3ShapePairKey(plain[i].shapeIdA, plain[i].shapeIdB, 0);
        hashes[i] = c.b3KeyHash(keys[i]);
        prefetchHash(&bp.pairSet, hashes[i]);
    }

    // Cull existing pairs.
    var candidates: [candidate_batch]CandidatePair = undefined;
    var count2: usize = 0;
    for (0..plainCount) |i| {
        if (c.b3ContainsHashedKey(&bp.pairSet, keys[i], hashes[i]) == false) {
            candidates[count2] = plain[i];
            keys[count2] = keys[i];
            count2 += 1;
        }
    }

    // Prefetch shapes.
    const shapes = world.shapes.data;
    for (candidates[0..count2]) |candidate| {
        prefetch(shapes + @as(usize, @intCast(candidate.shapeIdA)));
        prefetch(shapes + @as(usize, @intCast(candidate.shapeIdB)));
    }

    // Filter candidates.
    for (candidates[0..count2], keys[0..count2]) |candidate, key| {
        if (shouldCreatePair(world, candidate.shapeIdA, candidate.shapeIdB)) {
            // The pair passed the gauntlet. A new contact will be created.
            array.push(context.pairKeys, key);
        }
    }
}

inline fn addCandidatePair(shapeIdA: c_int, shapeIdB: c_int, context: *PairContext) void {
    // Follow shape index order.
    const candidate = &context.batch[@intCast(context.batchCount)];
    candidate.shapeIdA = c.b3MinInt(shapeIdA, shapeIdB);
    candidate.shapeIdB = c.b3MaxInt(shapeIdA, shapeIdB);
    context.batchCount += 1;
    if (context.batchCount == candidate_batch) {
        flushCandidatePairs(context);
    }
}

// Did either move and if so do they overlap?
inline fn testPair(a: *const Node, b: *const Node) bool {
    if (((a.flagIndex | b.flagIndex) & moved_node) == 0) {
        return false;
    }

    return overlapV(&a.aabb, &b.aabb);
}

fn collideProxyAndSubtree(proxy: *const Node, nodes: [*]const Node, pairIndex: c_int, context: *PairContext) void {
    const proxyMark = proxy.flagIndex & moved_node;
    const boxv = loadAABBV(&proxy.aabb);
    const shapeId = proxy.unnamed_0.shapeIndex;

    var stack: [tree_stack_size]c_int = undefined;
    var stackCount: usize = 0;
    stack[stackCount] = pairIndex;
    stackCount += 1;

    while (stackCount > 0) {
        stackCount -= 1;
        const pair: usize = @intCast(stack[stackCount]);
        for (0..2) |i| {
            const node = &nodes[pair + i];
            if (((node.flagIndex | proxyMark) & moved_node) == 0) {
                continue;
            }

            if (overlapNode(boxv, node) == false) {
                continue;
            }

            if (c.b3IsLeaf(node)) {
                addCandidatePair(shapeId, node.unnamed_0.shapeIndex, context);
            } else {
                if (stackCount < tree_stack_size) {
                    stack[stackCount] = c.b3GetLeftChild(node);
                    stackCount += 1;
                } else {
                    base.assert(stackCount < tree_stack_size);
                }
            }
        }
    }
}

// Helper for collideCrossPairs to avoid code duplication.
inline fn visitPair(arrayA: [*]const Node, arrayB: [*]const Node, nodeA: *const Node, nodeB: *const Node, stack: *[tree_stack_size]IndexPair, stackCount: *usize, context: *PairContext) void {
    if (testPair(nodeA, nodeB) == false) {
        return;
    }

    const leafA = c.b3IsLeaf(nodeA);
    const leafB = c.b3IsLeaf(nodeB);
    if (leafA and leafB) {
        addCandidatePair(nodeA.unnamed_0.shapeIndex, nodeB.unnamed_0.shapeIndex, context);
    } else if (leafA) {
        collideProxyAndSubtree(nodeA, arrayB, c.b3GetLeftChild(nodeB), context);
    } else if (leafB) {
        collideProxyAndSubtree(nodeB, arrayA, c.b3GetLeftChild(nodeA), context);
    } else {
        if (stackCount.* < tree_stack_size) {
            stack[stackCount.*] = .{ .a = c.b3GetLeftChild(nodeA), .b = c.b3GetLeftChild(nodeB) };
            stackCount.* += 1;
        } else {
            base.assert(stackCount.* < tree_stack_size);
        }
    }
}

// This collides two sub-trees against each other. They can live in the same dynamic tree.
// This can only generate pairs cross sub-tree, but not within a sub-tree. This fact means
// this does not generate duplicate pairs.
// For example consider the full binary tree A (B (D  E) C (F G))
// Colliding children of A (B and C) can give pairs (D,F) (D,G) (E,F) and (E,G).
// Then colliding children of B can give the pair (D,E) and for C (F,G).
// So no duplicates even when used for self-collision.
// Whenever a proxy is moved, the flag is propagated up the hierarchy to the root. So
// self collision gathers all those moved internal nodes and collides their subtrees together.
// See Real-time collision detection section 6.3.2. This is faster than querying every moved
// proxy against the whole tree. Scaling is linear instead of linear * log.
// Many other physics engines do this (Bepu, Rapier, etc). So nothing new here.
fn collideCrossPairs(arrayA: [*]const Node, arrayB: [*]const Node, subtreeA: *const Node, subtreeB: *const Node, context: *PairContext) void {
    var stack: [tree_stack_size]IndexPair = undefined;
    var stackCount: usize = 0;

    // Seed the stack.
    visitPair(arrayA, arrayB, subtreeA, subtreeB, &stack, &stackCount, context);

    while (stackCount > 0) {
        stackCount -= 1;
        const pair = stack[stackCount];
        const a: usize = @intCast(pair.a);
        const b: usize = @intCast(pair.b);
        for (0..2) |i| {
            for (0..2) |j| {
                visitPair(arrayA, arrayB, &arrayA[a + i], &arrayB[b + j], &stack, &stackCount, context);
            }
        }
    }
}

// This takes moved internal nodes and collides their sub-trees against each other.
fn selfPairsTask(startIndex: c_int, endIndex: c_int, workerIndex: c_int, context: ?*anyopaque) callconv(.c) void {
    const world: *World = @ptrCast(@alignCast(context.?));
    const bp = &world.broadPhase;
    const tree = &bp.trees[c.b3_dynamicBody];
    const nodes: [*]const Node = tree.nodes;
    const siblingIndices = bp.movedSiblings;

    var pairContext: PairContext = .{
        .world = world,
        .pairKeys = &array.get(&world.taskContexts, workerIndex).pairKeys,
    };

    for (@intCast(startIndex)..@intCast(endIndex)) |i| {
        const nodeIndex: usize = @intCast(siblingIndices[i]);
        collideCrossPairs(nodes, nodes, &nodes[nodeIndex], &nodes[nodeIndex + 1], &pairContext);
    }

    flushCandidatePairs(&pairContext);
}

// This does a serial cross-tree breadth first search until the queue is full. Then it returns
// the queue pairs as seeds for a parallel search.
fn gatherCrossSeeds(treeA: *const c.b3DynamicTree, treeB: *const c.b3DynamicTree, seeds: [*]NodePair) c_int {
    const nodesA: [*]const Node = treeA.nodes;
    const nodesB: [*]const Node = treeB.nodes;

    // Breadth-first search from the two roots as one pair. An empty tree has a sentinel root that
    // survives nothing.
    var queue: [2 * cross_seed_count]NodePair = undefined;
    const mask = 2 * cross_seed_count - 1;
    var head: c_int = 0;
    var tail: c_int = 0;

    const rootA = &nodesA[root_node];
    const rootB = &nodesB[root_node];
    if (testPair(rootA, rootB)) {
        queue[@intCast(tail & mask)] = .{ .a = rootA.*, .b = rootB.* };
        tail += 1;
    }

    var seedCount: c_int = 0;
    while (head < tail and seedCount + (tail - head) + 3 < cross_seed_count) {
        const pair = queue[@intCast(head & mask)];
        head += 1;

        if (c.b3IsLeaf(&pair.a) or c.b3IsLeaf(&pair.b)) {
            seeds[@intCast(seedCount)] = pair;
            seedCount += 1;
            continue;
        }

        const a = nodesA + @as(usize, @intCast(c.b3GetLeftChild(&pair.a)));
        const b = nodesB + @as(usize, @intCast(c.b3GetLeftChild(&pair.b)));

        // Nodes have two children each, so four combinations.
        for (0..2) |i| {
            for (0..2) |j| {
                if (testPair(&a[i], &b[j])) {
                    queue[@intCast(tail & mask)] = .{ .a = a[i], .b = b[j] };
                    tail += 1;
                }
            }
        }
    }

    while (head < tail) {
        seeds[@intCast(seedCount)] = queue[@intCast(head & mask)];
        seedCount += 1;
        head += 1;
    }

    return seedCount;
}

const CrossContext = extern struct {
    world: *World,
    seeds: [2 * cross_seed_count]NodePair,
    staticSeedCount: c_int,
    crossMoveCount: c_int,
    dynamicMoveCount: c_int,
    checkCompounds: bool,
};

fn crossContextOf(bp: *c.b3BroadPhase) *CrossContext {
    return @ptrCast(@alignCast(bp.crossContext.?));
}

fn crossPairsTask(startIndex: c_int, endIndex: c_int, workerIndex: c_int, context: ?*anyopaque) callconv(.c) void {
    const crossContext: *CrossContext = @ptrCast(@alignCast(context.?));
    const world = crossContext.world;
    const bp = &world.broadPhase;
    const staticNodes: [*]const Node = bp.trees[c.b3_staticBody].nodes;
    const kinematicNodes: [*]const Node = bp.trees[c.b3_kinematicBody].nodes;
    const dynamicNodes: [*]const Node = bp.trees[c.b3_dynamicBody].nodes;

    var pairContext: PairContext = .{
        .world = world,
        .pairKeys = &array.get(&world.taskContexts, workerIndex).pairKeys,
    };

    // Static seeds come first, so the two passes are contiguous sub-ranges. The batch is drained
    // between them because only the static pass can meet a compound.
    const staticEnd = c.b3MinInt(endIndex, crossContext.staticSeedCount);

    pairContext.checkCompounds = crossContext.checkCompounds;
    var i = startIndex;
    while (i < staticEnd) : (i += 1) {
        const seed = crossContext.seeds[@intCast(i)];
        collideCrossPairs(dynamicNodes, staticNodes, &seed.a, &seed.b, &pairContext);
    }
    flushCandidatePairs(&pairContext);

    pairContext.checkCompounds = false;
    i = c.b3MaxInt(startIndex, crossContext.staticSeedCount);
    while (i < endIndex) : (i += 1) {
        const seed = crossContext.seeds[@intCast(i)];
        collideCrossPairs(dynamicNodes, kinematicNodes, &seed.a, &seed.b, &pairContext);
    }
    flushCandidatePairs(&pairContext);
}

fn updateTreesTask(context: ?*anyopaque) callconv(.c) void {
    const world: *World = @ptrCast(@alignCast(context.?));
    _ = c.b3DynamicTree_Rebuild(&world.broadPhase.trees[c.b3_dynamicBody], false);
    _ = c.b3DynamicTree_Rebuild(&world.broadPhase.trees[c.b3_kinematicBody], false);
}

pub export fn b3BeginPairs(world: *World) bool {
    const bp = &world.broadPhase;

    var needUpdate = c.b3HasTreeMoved(&bp.trees[c.b3_staticBody]);
    needUpdate = needUpdate or c.b3NeedsRebuild(&bp.trees[c.b3_kinematicBody]);
    needUpdate = needUpdate or c.b3NeedsRebuild(&bp.trees[c.b3_dynamicBody]);

    if (needUpdate == false) {
        return false;
    }

    const alloc = &world.stack;

    for (0..@intCast(world.workerCount)) |i| {
        array.clear(&world.taskContexts.data[i].pairKeys);
    }

    // Generate pairs by querying the dynamic body tree against itself and against
    // the kinematic and static trees.
    {
        // Get the sibling pairs of the dynamic body tree that have moved.
        const dynamicTree = &bp.trees[c.b3_dynamicBody];
        const pairCapacity = c.b3MaxInt(@divTrunc(dynamicTree.nodeEnd, 2), 1);
        bp.movedSiblings = @ptrCast(@alignCast(c.b3StackAlloc(alloc, pairCapacity * @sizeOf(c_int), "moved pairs")));
        const dynamicMoveCount = gatherMovedSiblings(dynamicTree, bp.movedSiblings);

        const crossContext: *CrossContext = @ptrCast(@alignCast(c.b3StackAlloc(alloc, @sizeOf(CrossContext), "cross context")));
        bp.crossContext = @ptrCast(crossContext);

        // Get seeds for colliding against the static and kinematic trees.
        const staticSeedCount = gatherCrossSeeds(dynamicTree, &bp.trees[c.b3_staticBody], &crossContext.seeds);
        base.assert(staticSeedCount <= cross_seed_count);
        const kinematicSeedCount = gatherCrossSeeds(dynamicTree, &bp.trees[c.b3_kinematicBody], crossContext.seeds[@intCast(staticSeedCount)..].ptr);
        base.assert(kinematicSeedCount <= cross_seed_count);

        crossContext.world = world;
        crossContext.staticSeedCount = staticSeedCount;
        crossContext.crossMoveCount = staticSeedCount + kinematicSeedCount;
        crossContext.dynamicMoveCount = dynamicMoveCount;
        crossContext.checkCompounds = world.compoundShapeCount > 0;

        // Collide the dynamic body tree against the static and kinematic trees.
        c.b3StageParallelFor(world, c.b3_taskPairs, crossPairsTask, crossContext.crossMoveCount, 1, crossContext);
    }

    return true;
}

pub export fn b3StageSelfPairs(world: *World) void {
    // Collide the dynamic body tree against itself.
    c.b3StageParallelFor(world, c.b3_taskPairs, selfPairsTask, crossContextOf(&world.broadPhase).dynamicMoveCount, 64, world);
}

pub export fn b3EndPairs(world: *World) void {
    const bp = &world.broadPhase;
    const alloc = &world.stack;

    c.b3StackFree(alloc, bp.crossContext);
    bp.crossContext = null;

    c.b3DynamicTree_ClearMoved(&bp.trees[c.b3_staticBody]);

    // Update stale trees.
    c.b3StageDeferredTask(world.stepContext, c.b3_taskTreeRebuild, updateTreesTask, world);

    // Pairs arrive in deterministic order but scrambled relative to body and shape order.
    // Sorting them here improves solver performance and makes contact order independent of
    // tree structure.
    const workerCount: usize = @intCast(world.workerCount);
    var pairCount: c_int = 0;
    for (world.taskContexts.data[0..workerCount]) |*taskContext| {
        pairCount += taskContext.pairKeys.count;
    }

    const pairKeys: [*]u64 = @ptrCast(@alignCast(c.b3StackAlloc(alloc, c.b3MaxInt(pairCount, 1) * @sizeOf(u64), "pair keys")));
    var keyCount: usize = 0;
    for (world.taskContexts.data[0..workerCount]) |*taskContext| {
        const workerKeys = &taskContext.pairKeys;
        if (workerKeys.count > 0) {
            const n: usize = @intCast(workerKeys.count);
            @memcpy(pairKeys[keyCount..][0..n], workerKeys.data[0..n]);
            keyCount += n;
        }
    }

    base.assert(keyCount == pairCount);

    // QSORT( pairCount, LESS, SWAP ) on plain u64 keys: any correct sort gives the same order.
    std.mem.sortUnstable(u64, pairKeys[0..@intCast(pairCount)], {}, std.sort.asc(u64));

    for (0..keyCount) |i| {
        const key = pairKeys[i];

        // The traversal is cross subtree and the seeds are disjoint, so a duplicate key means a
        // real bug. Trap it in a validation build, and skip rather than double add to the pair
        // set, which a later destroy would then remove once.
        const duplicate = i > 0 and key == pairKeys[i - 1];
        if (c.B3_ENABLE_VALIDATION != 0) base.assert(duplicate == false);
        if (duplicate) {
            continue;
        }

        const shapeIdA: c_int = @intCast((key >> (64 - c.B3_SHAPE_POWER)) & c.B3_SHAPE_MASK);
        const shapeIdB: c_int = @intCast((key >> (64 - 2 * c.B3_SHAPE_POWER)) & c.B3_SHAPE_MASK);
        const childIndex: c_int = @intCast(key & c.B3_CHILD_MASK);

        const shapeA = array.get(&world.shapes, shapeIdA);
        const shapeB = array.get(&world.shapes, shapeIdB);

        c.b3CreateContact(world, shapeA, shapeB, childIndex);
    }

    c.b3StackFree(alloc, pairKeys);

    c.b3StackFree(alloc, bp.movedSiblings);
    bp.movedSiblings = null;

    c.b3ValidateSolverSets(world);
}

pub export fn b3BroadPhase_TestOverlap(bp: *const c.b3BroadPhase, proxyKeyA: c_int, proxyKeyB: c_int) bool {
    const typeIndexA = proxyTypeOf(proxyKeyA);
    const proxyIdA = proxyIdOf(proxyKeyA);
    const typeIndexB = proxyTypeOf(proxyKeyB);
    const proxyIdB = proxyIdOf(proxyKeyB);

    const aabbA = c.b3DynamicTree_GetAABB(&bp.trees[typeIndexA], proxyIdA);
    const aabbB = c.b3DynamicTree_GetAABB(&bp.trees[typeIndexB], proxyIdB);
    return c.b3AABB_Overlaps(aabbA, aabbB);
}

pub export fn b3BroadPhase_GetShapeIndex(bp: *c.b3BroadPhase, proxyKey: c_int) c_int {
    const typeIndex = proxyTypeOf(proxyKey);
    const proxyId = proxyIdOf(proxyKey);

    return @bitCast(@as(u32, @truncate(c.b3DynamicTree_GetUserData(&bp.trees[typeIndex], proxyId))));
}

pub export fn b3ValidateBroadPhase(bp: *const c.b3BroadPhase) void {
    c.b3DynamicTree_Validate(&bp.trees[c.b3_dynamicBody]);
    c.b3DynamicTree_Validate(&bp.trees[c.b3_kinematicBody]);

    // todo validate every shape AABB is contained in tree AABB
}

pub export fn b3ValidateNoMoved(bp: *const c.b3BroadPhase) void {
    if (c.B3_ENABLE_VALIDATION == 1) {
        for (&bp.trees) |*tree| {
            c.b3DynamicTree_ValidateNoMoved(tree);
        }
    }
}

test "SSE AABB overlap matches the scalar test" {
    const box = AABB{ .lowerBound = .{ .x = 0, .y = 0, .z = 0 }, .upperBound = .{ .x = 1, .y = 1, .z = 1 } };
    const touching = AABB{ .lowerBound = .{ .x = 1, .y = 0.5, .z = 0.5 }, .upperBound = .{ .x = 2, .y = 2, .z = 2 } };
    const apartZ = AABB{ .lowerBound = .{ .x = 0, .y = 0, .z = 1.5 }, .upperBound = .{ .x = 1, .y = 1, .z = 2 } };
    try std.testing.expect(overlapV(&box, &touching));
    try std.testing.expect(!overlapV(&box, &apartZ));
    try std.testing.expectEqual(c.b3AABB_Overlaps(box, apartZ), overlapV(&box, &apartZ));
}
