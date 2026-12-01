//! Port of src/dynamic_tree.c: the dynamic AABB tree (BVH) under the broad-phase and the
//! shape queries. Queries, refit and rebuild run every step, so the loops stay as tight as
//! the C's. Only the median-split build is ported: B3_TREE_HEURISTIC is 0 in the C, which
//! compiles its SAH partition out.
const std = @import("std");
const build_options = @import("build_options");
const base = @import("base.zig");
const c = base.c;

const Node = c.b3TreeNode;
const Proxy = c.b3TreeProxy;
const Tree = c.b3DynamicTree;
const View = c.b3TreeView;
const AABB = c.b3AABB;
const Vec3 = c.b3Vec3;
const Stats = c.b3TreeStats;

const null_index = c.B3_NULL_INDEX;
const root = c.B3_ROOT_NODE;
const stack_size = c.B3_TREE_STACK_SIZE;
const moved_flag: u32 = c.B3_MOVED_NODE;
const leaf_flag: u32 = c.B3_LEAF_NODE;
const index_mask: u32 = c.B3_NODE_INDEX_MASK;
const empty_flags: u32 = c.B3_EMPTY_NODE;
const flt_max = std.math.floatMax(f32);

/// B3_ENABLE_VALIDATION is 0 in the C (NDEBUG). -Dassert=true turns it on here, so the
/// asserted run also checks the tree invariants and the B3_VALIDATE preconditions.
const validation = build_options.assert;

fn ix(i: c_int) usize {
    return @intCast(i);
}

/// A traversal stack left uninitialized as in the C: ReleaseSafe would otherwise fill
/// `undefined` with 0xaa, a 2-12 KB memset per query. Only entries below the count are read.
inline fn uninit(comptime T: type) T {
    @setRuntimeSafety(false);
    var s: T = undefined;
    _ = &s;
    return s;
}

fn bytes(comptime T: type, n: c_int) usize {
    return @as(usize, @intCast(n)) * @sizeOf(T);
}

fn alloc(comptime T: type, n: c_int) [*c]T {
    return @ptrCast(@alignCast(c.b3Alloc(bytes(T, n))));
}

fn allocZero(comptime T: type, n: c_int) [*c]T {
    return @ptrCast(@alignCast(c.b3AllocZero(bytes(T, n))));
}

fn free(comptime T: type, mem: [*c]T, n: c_int) void {
    c.b3Free(@ptrCast(mem), bytes(T, n));
}

/// B3_GROW_ZERO
fn growZero(comptime T: type, mem: [*c]T, old: c_int, new: c_int) [*c]T {
    return @ptrCast(@alignCast(c.b3GrowAllocZeroed(@ptrCast(mem), @intCast(bytes(T, old)), @intCast(bytes(T, new)))));
}

// simd_sse2.h's b3AABBV and b3V32 helpers: translate-c cannot take their _mm shuffles.
// Lane 3 is padding, as in the C, and every test masks it off.
const V4 = @Vector(4, f32);
const AABBV = struct { lower: V4, upper: V4 };

/// lower = {lx, ly, lz, ux}, upper = {ux, uy, uz, uz}: two unaligned loads inside the box.
inline fn loadAABBV(aabb: *const AABB) AABBV {
    const f: [*]const f32 = @ptrCast(aabb);
    const v1: V4 = f[2..6].*;
    return .{ .lower = f[0..4].*, .upper = @shuffle(f32, v1, undefined, [4]i32{ 1, 2, 3, 3 }) };
}

/// _mm_min_ps / _mm_max_ps: the second operand when the compare fails (NaN, equal zeros).
inline fn minV(a: V4, b: V4) V4 {
    return @select(f32, a < b, a, b);
}

inline fn maxV(a: V4, b: V4) V4 {
    return @select(f32, a > b, a, b);
}

/// _mm_movemask_ps(m) & 7
inline fn mask3(m: @Vector(4, bool)) u4 {
    return @as(u4, @bitCast(m)) & 7;
}

inline fn overlapNode(box: AABBV, node: *const Node) bool {
    const b = loadAABBV(&node.aabb);
    return (mask3(box.lower <= b.upper) & mask3(b.lower <= box.upper)) == 7;
}

inline fn unionAABBV(a: AABBV, b: AABBV) AABBV {
    return .{ .lower = minV(a.lower, b.lower), .upper = maxV(a.upper, b.upper) };
}

inline fn unionPairV(pair: [*]const Node) AABBV {
    return unionAABBV(loadAABBV(&pair[0].aabb), loadAABBV(&pair[1].aabb));
}

inline fn toAABB(v: AABBV) AABB {
    return .{
        .lowerBound = .{ .x = v.lower[0], .y = v.lower[1], .z = v.lower[2] },
        .upperBound = .{ .x = v.upper[0], .y = v.upper[1], .z = v.upper[2] },
    };
}

/// b3UnionV
inline fn unionV(a: AABB, b: AABB) AABB {
    return toAABB(unionAABBV(loadAABBV(&a), loadAABBV(&b)));
}

/// b3StoreAABBV: writes the box when `condition`, else writes the old one back. Branch free.
inline fn storeAABBV(aabb: *AABB, v: AABBV, condition: bool) void {
    const f: *[6]f32 = @ptrCast(aabb);
    const raw = @shuffle(f32, v.lower, v.upper, [6]i32{ 0, 1, 2, -1, -2, -3 });
    const old: @Vector(6, f32) = f.*;
    f.* = @select(f32, @as(@Vector(6, bool), @splat(condition)), raw, old);
}

/// b3LoadV: {x, y, z, 0}
inline fn loadV(v: Vec3) V4 {
    return .{ v.x, v.y, v.z, 0 };
}

/// b3AbsV = max(0 - a, a)
inline fn absV(a: V4) V4 {
    return maxV(@as(V4, @splat(0)) - a, a);
}

const yzx = [4]i32{ 1, 2, 0, 3 };
const zxy = [4]i32{ 2, 0, 1, 3 };

inline fn crossV(a: V4, b: V4) V4 {
    return @shuffle(f32, a, undefined, yzx) * @shuffle(f32, b, undefined, zxy) -
        @shuffle(f32, a, undefined, zxy) * @shuffle(f32, b, undefined, yzx);
}

inline fn modifiedCrossV(a: V4, b: V4) V4 {
    return @shuffle(f32, a, undefined, yzx) * @shuffle(f32, b, undefined, zxy) +
        @shuffle(f32, a, undefined, zxy) * @shuffle(f32, b, undefined, yzx);
}

/// b3TestBoundsRayOverlap: SAT edge separation of a ray and an AABB (Gino, p80).
inline fn testBoundsRayOverlap(nodeMin: V4, nodeMax: V4, rayStart: V4, rayDelta: V4) bool {
    const nodeCenter = @as(V4, @splat(0.5)) * (nodeMin + nodeMax);
    const nodeExtent = nodeMax - nodeCenter;
    const start = rayStart - nodeCenter;
    const edgeSeparation = absV(crossV(rayDelta, start)) - modifiedCrossV(absV(rayDelta), nodeExtent);
    return mask3(edgeSeparation <= @as(V4, @splat(0))) == 7;
}

// The free sibling pair list is chained through the parent index of their first node. A pair
// comes from the free list when there is one and from the bump pointer otherwise. A rebuild
// empties the free list, so allocations can just bump.
fn allocateSiblingPair(tree: *Tree) c_int {
    if (tree.pairFreeList != null_index) {
        const pair = tree.pairFreeList;
        tree.pairFreeList = tree.parents[ix(pair)];
        return pair;
    }

    // Extend the bump allocator if needed.
    if (tree.nodeEnd + 2 > tree.nodeCapacity) {
        const oldCapacity = tree.nodeCapacity;
        var newCapacity = oldCapacity + (oldCapacity >> 1);
        newCapacity += newCapacity & 1;
        tree.nodes = growZero(Node, tree.nodes, oldCapacity, newCapacity);
        tree.parents = growZero(i32, tree.parents, oldCapacity, newCapacity);
        tree.nodeCapacity = newCapacity;

        // The spare has to match, the rebuild allocates it again.
        free(Node, tree.swapNodes, oldCapacity);
        tree.swapNodes = null;
    }

    const pair = tree.nodeEnd;
    tree.nodeEnd += 2;
    return pair;
}

fn freePair(tree: *Tree, pair: c_int) void {
    base.assert((pair & 1) == 0 and 2 <= pair and pair < tree.nodeEnd);
    tree.nodes[ix(pair)] = c.b3MakeEmptyNode();
    tree.nodes[ix(pair + 1)] = c.b3MakeEmptyNode();
    tree.parents[ix(pair)] = tree.pairFreeList;
    tree.parents[ix(pair + 1)] = null_index;
    tree.pairFreeList = pair;
}

/// Chains proxies [from, capacity) into a free list ending in B3_NULL_INDEX.
fn linkFreeProxies(proxies: [*c]Proxy, from: c_int, capacity: c_int) void {
    var i = from;
    while (i < capacity - 1) : (i += 1) {
        proxies[ix(i)].node = null_index;
        proxies[ix(i)].next = i + 1;
    }
    proxies[ix(capacity - 1)].node = null_index;
    proxies[ix(capacity - 1)].next = null_index;
}

pub export fn b3DynamicTree_Create(proxyCapacity: c_int) Tree {
    const capacity = c.b3MaxInt(proxyCapacity, 16);

    // Zeroed, padding included, for deterministic serialization. The rebuild arrays stay NULL.
    var tree = std.mem.zeroes(Tree);
    tree.version = c.B3_DYNAMIC_TREE_VERSION;

    // A tree of n proxies has 2n - 1 nodes plus the empty node beside the root
    tree.nodeCapacity = 2 * capacity;
    tree.nodes = allocZero(Node, tree.nodeCapacity);
    tree.parents = allocZero(i32, tree.nodeCapacity);
    tree.pairFreeList = null_index;

    // The root and the empty node always exist
    tree.nodes[root] = c.b3MakeEmptyNode();
    tree.nodes[root + 1] = c.b3MakeEmptyNode();
    tree.parents[root] = null_index;
    tree.parents[root + 1] = null_index;

    // This is the bump index.
    tree.nodeEnd = 2;
    tree.dfsOrdered = true;

    tree.proxyCapacity = capacity;
    tree.proxyCount = 0;
    tree.proxies = allocZero(Proxy, tree.proxyCapacity);
    linkFreeProxies(tree.proxies, 0, tree.proxyCapacity);
    tree.proxyFreeList = 0;
    return tree;
}

pub export fn b3DynamicTree_Destroy(tree: *Tree) void {
    free(Node, tree.nodes, tree.nodeCapacity);
    free(i32, tree.parents, tree.nodeCapacity);
    free(Proxy, tree.proxies, tree.proxyCapacity);
    free(Node, tree.swapNodes, tree.nodeCapacity);
    free(i32, tree.leafIndices, tree.rebuildCapacity);
    free(Node, tree.leafNodes, tree.rebuildCapacity);
    free(AABB, tree.leafBoxes, tree.rebuildCapacity);
    free(Vec3, tree.leafCenters, tree.rebuildCapacity);
    free(i32, tree.binIndices, tree.rebuildCapacity);
    @memset(std.mem.asBytes(tree), 0);
}

// Allocate a proxy from the pool. Grow the pool if necessary.
fn allocateProxy(tree: *Tree) c_int {
    if (tree.proxyFreeList == null_index) {
        base.assert(tree.proxyCount == tree.proxyCapacity);

        // The free list is empty. Rebuild a bigger pool.
        // A restored pool can have capacity 1, so guarantee strict growth.
        const oldCapacity = tree.proxyCapacity;
        tree.proxyCapacity += c.b3MaxInt(oldCapacity >> 1, 1);
        tree.proxies = growZero(Proxy, tree.proxies, oldCapacity, tree.proxyCapacity);
        linkFreeProxies(tree.proxies, oldCapacity, tree.proxyCapacity);
        tree.proxyFreeList = oldCapacity;
    }

    // Peel a proxy off the free list.
    const proxyIndex = tree.proxyFreeList;
    const proxy = &tree.proxies[ix(proxyIndex)];
    tree.proxyFreeList = proxy.next;
    proxy.* = .{ .userData = 0, .categoryBits = 0, .node = null_index, .next = null_index };
    tree.proxyCount += 1;
    return proxyIndex;
}

// Return a proxy to the pool.
fn freeProxy(tree: *Tree, proxyId: c_int) void {
    base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);
    base.assert(0 < tree.proxyCount);
    tree.proxies[ix(proxyId)].node = null_index;
    tree.proxies[ix(proxyId)].next = tree.proxyFreeList;
    tree.proxyFreeList = proxyId;
    tree.proxyCount -= 1;
}

inline fn nodeHeight(node: *const Node) c_int {
    return if (c.b3IsLeaf(node)) 0 else node.unnamed_0.height;
}

// The internal node above a children pair
inline fn makeInternalNode(nodes: [*]const Node, pair: c_int) Node {
    const c1 = &nodes[ix(pair)];
    const c2 = &nodes[ix(pair) + 1];
    return .{
        .aabb = toAABB(unionPairV(nodes + ix(pair))),
        .flagIndex = @as(u32, @intCast(pair)) | ((c1.flagIndex | c2.flagIndex) & moved_flag),
        .unnamed_0 = .{ .height = 1 + c.b3MaxInt(nodeHeight(c1), nodeHeight(c2)) },
    };
}

inline fn makeLeafNode(aabb: AABB, proxyId: c_int, userData: u64, moved: bool) Node {
    return .{
        .aabb = aabb,
        .flagIndex = @as(u32, @intCast(proxyId)) | leaf_flag | (if (moved) moved_flag else 0),
        .unnamed_0 = .{ .shapeIndex = @bitCast(@as(u32, @truncate(userData))) },
    };
}

// A node landed at a new index, so tell what hangs below it
inline fn linkChildren(tree: *Tree, nodeIndex: c_int) void {
    const node = &tree.nodes[ix(nodeIndex)];
    if (c.b3IsLeaf(node)) {
        tree.proxies[ix(c.b3GetProxyId(node))].node = nodeIndex;
    } else {
        const pair = ix(c.b3GetLeftChild(node));
        tree.parents[pair] = nodeIndex;
        tree.parents[pair + 1] = nodeIndex;
    }
}

// The sweep refit visits indices from high to low, so it needs every child above its parent
inline fn isNodeOrdered(nodes: [*]const Node, nodeIndex: c_int) bool {
    const node = &nodes[ix(nodeIndex)];
    return c.b3IsLeaf(node) or nodeIndex < c.b3GetLeftChild(node);
}

// Greedy algorithm for sibling selection using the SAH
// We have three nodes A-(B,C) and want to add a leaf D, there are three choices.
// 1: make a new parent for A and D : E-(A-(B,C), D)
// 2: associate D with B
//   a: B is a leaf : A-(E-(B,D), C)
//   b: B is an internal node: A-(B{D},C)
// 3: associate D with C
//   a: C is a leaf : A-(B, E-(C,D))
//   b: C is an internal node: A-(B, C{D})
// All of these have a clear cost except when B or C is an internal node. Hence we need to be greedy.

// The cost for cases 1, 2a, and 3a can be computed using the sibling cost formula.
// cost of sibling H = area(union(H, D)) + increased area of ancestors

// Suppose B (or C) is an internal node, then the lowest cost would be one of two cases:
// case1: D becomes a sibling of B
// case2: D becomes a descendant of B along with a new internal node of area(D).
fn findBestSibling(tree: *const Tree, boxD: AABB) c_int {
    const centerD = c.b3AABB_Center(boxD);
    const areaD = c.b3Perimeter(boxD);

    const nodes: [*]const Node = tree.nodes;
    var nodeIndex: usize = root;

    if (c.b3IsLeaf(&nodes[nodeIndex])) {
        return root;
    }

    const rootBox = nodes[nodeIndex].aabb;

    // Area of current node
    var areaBase = c.b3Perimeter(rootBox);

    // Area of inflated node
    var directCost = c.b3Perimeter(c.b3AABB_Union(rootBox, boxD));
    var inheritedCost: f32 = 0.0;

    var bestSibling = nodeIndex;
    var bestCost = directCost;

    // Descend the tree, following a single greedy path.
    while (true) {
        const child1 = ix(c.b3GetLeftChild(&nodes[nodeIndex]));
        const child2 = child1 + 1;

        // Cost of creating a new parent for this node and the new leaf
        const cost = directCost + inheritedCost;

        // Sometimes there are multiple identical costs within tolerance.
        // This breaks the ties using the centroid distance.
        if (cost < bestCost) {
            bestSibling = nodeIndex;
            bestCost = cost;
        }

        // Inheritance cost seen by children
        inheritedCost += directCost - areaBase;

        const leaf1 = c.b3IsLeaf(&nodes[child1]);
        const leaf2 = c.b3IsLeaf(&nodes[child2]);

        // Cost of descending into child 1
        var lowerCost1: f32 = flt_max;
        const box1 = nodes[child1].aabb;
        const directCost1 = c.b3Perimeter(c.b3AABB_Union(box1, boxD));
        var area1: f32 = 0.0;
        if (leaf1) {
            // Child 1 is a leaf
            // Cost of creating new node and increasing area of node P
            const cost1 = directCost1 + inheritedCost;
            if (cost1 < bestCost) {
                bestSibling = child1;
                bestCost = cost1;
            }
        } else {
            // Child 1 is an internal node
            area1 = c.b3Perimeter(box1);

            // Lower bound cost of inserting under child 1. The minimum accounts for two possibilities:
            // 1. Child1 could be the sibling with cost1 = inheritedCost + directCost1
            // 2. A descendant of child1 could be the sibling with the lower bound cost of
            //       cost1 = inheritedCost + (directCost1 - area1) + areaD
            // This minimum here leads to the minimum of these two costs.
            lowerCost1 = inheritedCost + directCost1 + c.b3MinFloat(areaD - area1, 0.0);
        }

        // Cost of descending into child 2
        var lowerCost2: f32 = flt_max;
        const box2 = nodes[child2].aabb;
        const directCost2 = c.b3Perimeter(c.b3AABB_Union(box2, boxD));
        var area2: f32 = 0.0;
        if (leaf2) {
            const cost2 = directCost2 + inheritedCost;
            if (cost2 < bestCost) {
                bestSibling = child2;
                bestCost = cost2;
            }
        } else {
            area2 = c.b3Perimeter(box2);
            lowerCost2 = inheritedCost + directCost2 + c.b3MinFloat(areaD - area2, 0.0);
        }

        if (leaf1 and leaf2) {
            break;
        }

        // Can the cost possibly be decreased?
        if (bestCost <= lowerCost1 and bestCost <= lowerCost2) {
            break;
        }

        if (lowerCost1 == lowerCost2 and !leaf1) {
            base.assert(lowerCost1 < flt_max);
            base.assert(lowerCost2 < flt_max);

            // No clear choice based on lower bound surface area. This can happen when both
            // children fully contain D. Fall back to node distance.
            const d1 = c.b3Sub(c.b3AABB_Center(box1), centerD);
            const d2 = c.b3Sub(c.b3AABB_Center(box2), centerD);
            lowerCost1 = c.b3LengthSquared(d1);
            lowerCost2 = c.b3LengthSquared(d2);
        }

        // Descend
        if (lowerCost1 < lowerCost2 and !leaf1) {
            nodeIndex = child1;
            areaBase = area1;
            directCost = directCost1;
        } else {
            nodeIndex = child2;
            areaBase = area2;
            directCost = directCost2;
        }
    }

    return @intCast(bestSibling);
}

// Swap a child of A with a grandchild under the other child.
// Example swapping B with G:
// (A (B (D E) C (F G)) -> (A (G) C (F B (D E))
fn swapNodes(tree: *Tree, iDown: c_int, iUp: c_int) void {
    const nodes: [*]Node = tree.nodes;
    std.mem.swap(Node, &nodes[ix(iDown)], &nodes[ix(iUp)]);
    linkChildren(tree, iDown);
    linkChildren(tree, iUp);

    if (!isNodeOrdered(nodes, iDown) or !isNodeOrdered(nodes, iUp)) {
        tree.dfsOrdered = false;
    }

    // The sibling of the node that went down holds a different subtree now
    const iC = iDown ^ 1;
    nodes[ix(iC)] = makeInternalNode(nodes, c.b3GetLeftChild(&nodes[ix(iC)]));
}

// Perform a left or right rotation if node A is imbalanced.
// Tree: (A (B (D E) C (F G))
fn rotateNodes(tree: *Tree, iA: c_int) void {
    const nodes: [*]const Node = tree.nodes;
    const A = &nodes[ix(iA)];
    base.assert(!c.b3IsLeaf(A));

    const iB = c.b3GetLeftChild(A);
    const iC = iB + 1;
    const B = &nodes[ix(iB)];
    const C = &nodes[ix(iC)];

    const leafB = c.b3IsLeaf(B);
    const leafC = c.b3IsLeaf(C);
    if (leafB and leafC) {
        return;
    }

    var bestDown: c_int = null_index;
    var bestUp: c_int = null_index;
    var bestDelta: f32 = 0.0;

    if (!leafC) {
        // Swap B with F or G
        const iF = c.b3GetLeftChild(C);
        const iG = iF + 1;
        const areaC = c.b3Perimeter(C.aabb);

        // B <-> F then C (B G)
        const deltaBF = c.b3Perimeter(unionV(B.aabb, nodes[ix(iG)].aabb)) - areaC;
        if (deltaBF < bestDelta) {
            bestDown = iB;
            bestUp = iF;
            bestDelta = deltaBF;
        }

        // B <-> G then C (F B)
        const deltaBG = c.b3Perimeter(unionV(B.aabb, nodes[ix(iF)].aabb)) - areaC;
        if (deltaBG < bestDelta) {
            bestDown = iB;
            bestUp = iG;
            bestDelta = deltaBG;
        }
    }

    if (!leafB) {
        // Swap C with D or E
        const iD = c.b3GetLeftChild(B);
        const iE = iD + 1;
        const areaB = c.b3Perimeter(B.aabb);

        // C <-> D then B (C E)
        const deltaCD = c.b3Perimeter(unionV(C.aabb, nodes[ix(iE)].aabb)) - areaB;
        if (deltaCD < bestDelta) {
            bestDown = iC;
            bestUp = iD;
            bestDelta = deltaCD;
        }

        // C <-> E then B (D C)
        const deltaCE = c.b3Perimeter(unionV(C.aabb, nodes[ix(iD)].aabb)) - areaB;
        if (deltaCE < bestDelta) {
            bestDown = iC;
            bestUp = iE;
            bestDelta = deltaCE;
        }
    }

    if (bestDown != null_index) {
        swapNodes(tree, bestDown, bestUp);
    }
}

fn insertLeaf(tree: *Tree, aabb: AABB, proxyId: c_int, moved: bool, shouldRotate: bool) void {
    const proxy = &tree.proxies[ix(proxyId)];
    const leaf = makeLeafNode(aabb, proxyId, proxy.userData, moved);

    if (c.b3IsEmptyNode(&tree.nodes[root])) {
        tree.nodes[root] = leaf;
        proxy.node = root;
        return;
    }

    const sibling = findBestSibling(tree, aabb);

    // The sibling's position becomes the new parent. The sibling moves down into a new pair
    // beside the leaf, which puts it below its own children when it is internal.
    const pair = allocateSiblingPair(tree);
    const nodes: [*]Node = tree.nodes;
    const parents: [*]i32 = tree.parents;

    nodes[ix(pair)] = nodes[ix(sibling)];
    nodes[ix(pair) + 1] = leaf;
    parents[ix(pair)] = sibling;
    parents[ix(pair) + 1] = sibling;
    linkChildren(tree, pair);
    proxy.node = pair + 1;

    nodes[ix(sibling)] = makeInternalNode(nodes, pair);

    if (!isNodeOrdered(nodes, sibling) or !isNodeOrdered(nodes, pair)) {
        tree.dfsOrdered = false;
    }

    // Walk back up the tree refitting ancestors, the root included.
    var index = sibling;
    while (index != null_index) {
        if (shouldRotate) {
            rotateNodes(tree, index);
        }

        nodes[ix(index)] = makeInternalNode(nodes, c.b3GetLeftChild(&nodes[ix(index)]));
        index = parents[ix(index)];
    }
}

fn removeLeaf(tree: *Tree, proxyId: c_int) void {
    const nodes: [*]Node = tree.nodes;
    const parents: [*]i32 = tree.parents;

    const leaf = tree.proxies[ix(proxyId)].node;
    base.assert(0 <= leaf and leaf < tree.nodeEnd);
    base.assert(c.b3IsLeaf(&nodes[ix(leaf)]) and c.b3GetProxyId(&nodes[ix(leaf)]) == proxyId);

    if (leaf == root) {
        nodes[root] = c.b3MakeEmptyNode();
        return;
    }

    // The sibling takes the parent's position and the pair is freed. This keeps the order,
    // the sibling only moves down.
    const parent = parents[ix(leaf)];
    nodes[ix(parent)] = nodes[ix(leaf ^ 1)];
    linkChildren(tree, parent);
    freePair(tree, leaf & ~@as(c_int, 1));

    // Update ancestors.
    var index = parents[ix(parent)];
    while (index != null_index) {
        nodes[ix(index)] = makeInternalNode(nodes, c.b3GetLeftChild(&nodes[ix(index)]));
        index = parents[ix(index)];
    }
}

/// B3_VALIDATE of a proxy box: valid, and no extent past B3_HUGE.
fn validateBox(aabb: AABB) void {
    if (!validation) return;
    const huge = 1.0e5 * c.b3GetLengthUnitsPerMeter();
    base.assert(c.b3IsValidAABB(aabb));
    base.assert(aabb.upperBound.x - aabb.lowerBound.x < huge);
    base.assert(aabb.upperBound.y - aabb.lowerBound.y < huge);
    base.assert(aabb.upperBound.z - aabb.lowerBound.z < huge);
}

// Create a proxy in the tree as a leaf node. We return the index of the node instead of a
// pointer so that we can grow the node pool.
pub export fn b3CreateTreeProxyInternal(tree: *Tree, aabb: AABB, categoryBits: u64, userData: u64, markMoved: bool) c_int {
    if (validation) base.assert(c.b3IsValidAABB(aabb));

    const proxyId = allocateProxy(tree);

    const proxy = &tree.proxies[ix(proxyId)];
    proxy.categoryBits = categoryBits;
    proxy.userData = userData;

    insertLeaf(tree, aabb, proxyId, markMoved, true);

    return proxyId;
}

pub export fn b3DynamicTree_CreateProxy(tree: *Tree, aabb: AABB, categoryBits: u64, userData: u64) c_int {
    return b3CreateTreeProxyInternal(tree, aabb, categoryBits, userData, false);
}

pub export fn b3DynamicTree_DestroyProxy(tree: *Tree, proxyId: c_int) void {
    base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);

    removeLeaf(tree, proxyId);
    freeProxy(tree, proxyId);
}

pub export fn b3DynamicTree_GetProxyCount(tree: *const Tree) c_int {
    return tree.proxyCount;
}

pub export fn b3DynamicTree_MoveProxyInternal(tree: *Tree, proxyId: c_int, aabb: AABB, markMoved: bool) void {
    validateBox(aabb);
    base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);

    removeLeaf(tree, proxyId);
    insertLeaf(tree, aabb, proxyId, markMoved, false);
}

pub export fn b3DynamicTree_MoveProxy(tree: *Tree, proxyId: c_int, aabb: AABB) void {
    b3DynamicTree_MoveProxyInternal(tree, proxyId, aabb, false);
}

pub export fn b3DynamicTree_EnlargeProxy(tree: *Tree, proxyId: c_int, aabb: AABB) void {
    validateBox(aabb);
    base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);

    const nodes: [*]Node = tree.nodes;
    const parents: [*]const i32 = tree.parents;

    var index = tree.proxies[ix(proxyId)].node;
    var node = &nodes[ix(index)];
    base.assert(c.b3IsLeaf(node));

    // Caller must ensure this
    if (validation) base.assert(!c.b3AABB_Contains(node.aabb, aabb));

    node.aabb = aabb;
    node.flagIndex |= moved_flag;

    index = parents[ix(index)];
    while (index != null_index) {
        node = &nodes[ix(index)];
        const changed = c.b3EnlargeAABB(&node.aabb, aabb);

        // This is marked to ensure the root is marked in this loop or the one below.
        node.flagIndex |= moved_flag;

        index = parents[ix(index)];

        if (!changed) {
            break;
        }
    }

    // Mark all the way up to the root.
    while (index != null_index) {
        node = &nodes[ix(index)];
        if (node.flagIndex & moved_flag != 0) {
            // Early out because this ancestor was previously ascended and marked as moved.
            break;
        }

        node.flagIndex |= moved_flag;
        index = parents[ix(index)];
    }
}

pub export fn b3DynamicTree_SetCategoryBits(tree: *Tree, proxyId: c_int, categoryBits: u64) void {
    base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);
    tree.proxies[ix(proxyId)].categoryBits = categoryBits;
}

pub export fn b3DynamicTree_GetCategoryBits(tree: *Tree, proxyId: c_int) u64 {
    base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);
    return tree.proxies[ix(proxyId)].categoryBits;
}

pub export fn b3DynamicTree_GetHeight(tree: *const Tree) c_int {
    const nodes: [*]const Node = tree.nodes;
    return nodeHeight(&nodes[root]);
}

// The area ratio is the thing that SAH seeks to minimize. SAH
// cannot do anything about leaf boxes or the root box. It seeks
// to minimize the area of all non-root internal nodes. Divide this
// by the root area to make the metric non-dimensional.
// So this becomes a meaningful measure of tree quality.
pub export fn b3DynamicTree_GetAreaRatio(tree: *const Tree) f32 {
    if (tree.proxyCount == 0) {
        return 0.0;
    }

    const nodes: [*]const Node = tree.nodes;
    const rootArea = c.b3Perimeter(nodes[root].aabb);
    if (rootArea <= 0.0) {
        return 0.0;
    }

    // Free nodes and the empty node are leaf tagged.
    var internalArea: f32 = 0.0;
    for (nodes[2..ix(tree.nodeEnd)]) |*node| {
        if (!c.b3IsLeaf(node)) {
            internalArea += c.b3Perimeter(node.aabb);
        }
    }

    return internalArea / rootArea;
}

pub export fn b3DynamicTree_GetRootBounds(tree: *const Tree) AABB {
    if (tree.proxyCount == 0) {
        return .{ .lowerBound = c.b3Vec3_zero, .upperBound = c.b3Vec3_zero };
    }

    return tree.nodes[root].aabb;
}

fn validateSubtree(tree: *const Tree, nodeIndex: c_int, leafCount: *c_int) c_int {
    base.assert(0 <= nodeIndex and nodeIndex < tree.nodeEnd);
    const node = &tree.nodes[ix(nodeIndex)];
    base.assert(!c.b3IsEmptyNode(node));
    base.assert(c.b3IsValidAABB(node.aabb));

    if (c.b3IsLeaf(node)) {
        const proxyId = c.b3GetProxyId(node);
        base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);
        base.assert(tree.proxies[ix(proxyId)].node == nodeIndex);
        base.assert(@as(i32, @bitCast(@as(u32, @truncate(tree.proxies[ix(proxyId)].userData)))) == node.unnamed_0.shapeIndex);
        leafCount.* += 1;
        return 0;
    }

    const pair = c.b3GetLeftChild(node);
    base.assert((pair & 1) == 0 and 2 <= pair and pair < tree.nodeEnd);
    base.assert(tree.parents[ix(pair)] == nodeIndex);
    base.assert(tree.parents[ix(pair + 1)] == nodeIndex);
    base.assert(!tree.dfsOrdered or nodeIndex < pair);

    const c1 = &tree.nodes[ix(pair)];
    const c2 = &tree.nodes[ix(pair + 1)];
    base.assert(c.b3AABB_Contains(node.aabb, c1.aabb));
    base.assert(c.b3AABB_Contains(node.aabb, c2.aabb));
    base.assert(c.b3IsNodeMoved(node) == (c.b3IsNodeMoved(c1) or c.b3IsNodeMoved(c2)));

    // A bad tree can stack overflow, but that is validation on its own.
    const height1 = validateSubtree(tree, pair, leafCount);
    const height2 = validateSubtree(tree, pair + 1, leafCount);
    const height = 1 + c.b3MaxInt(height1, height2);
    base.assert(node.unnamed_0.height == height);
    return height;
}

pub export fn b3DynamicTree_Validate(tree: *const Tree) void {
    if (!validation) return;

    base.assert(2 <= tree.nodeEnd and tree.nodeEnd <= tree.nodeCapacity);
    base.assert((tree.nodeEnd & 1) == 0);
    base.assert(tree.parents[root] == null_index);
    base.assert(c.b3IsEmptyNode(&tree.nodes[root + 1]));

    var freePairCount: c_int = 0;
    var pair = tree.pairFreeList;
    while (pair != null_index) {
        base.assert((pair & 1) == 0 and 2 <= pair and pair < tree.nodeEnd);
        base.assert(c.b3IsEmptyNode(&tree.nodes[ix(pair)]));
        base.assert(c.b3IsEmptyNode(&tree.nodes[ix(pair + 1)]));
        pair = tree.parents[ix(pair)];
        freePairCount += 1;
        base.assert(2 * freePairCount < tree.nodeEnd);
    }

    // Validate proxy free list.
    var freeProxyCount: c_int = 0;
    var freeIndex = tree.proxyFreeList;
    while (freeIndex != null_index) {
        base.assert(0 <= freeIndex and freeIndex < tree.proxyCapacity);
        base.assert(tree.proxies[ix(freeIndex)].node == null_index);
        freeIndex = tree.proxies[ix(freeIndex)].next;
        freeProxyCount += 1;
    }
    base.assert(tree.proxyCount + freeProxyCount == tree.proxyCapacity);

    base.assert(tree.nodeEnd == 2 * c.b3MaxInt(tree.proxyCount, 1) + 2 * freePairCount);

    if (tree.proxyCount == 0) {
        base.assert(c.b3IsEmptyNode(&tree.nodes[root]));
        return;
    }

    var leafCount: c_int = 0;
    _ = validateSubtree(tree, root, &leafCount);
    base.assert(leafCount == tree.proxyCount);
}

pub export fn b3DynamicTree_ValidateNoMoved(tree: *const Tree) void {
    if (!validation) return;
    const nodes: [*]const Node = tree.nodes;
    for (nodes[0..ix(tree.nodeEnd)]) |*node| {
        base.assert(!c.b3IsNodeMoved(node));
    }
}

pub export fn b3DynamicTree_GetByteCount(tree: *const Tree) c_int {
    var size: usize = @sizeOf(Tree);
    size += bytes(Node, tree.nodeCapacity);
    size += bytes(i32, tree.nodeCapacity);
    size += bytes(Proxy, tree.proxyCapacity);
    size += if (tree.swapNodes == null) 0 else bytes(Node, tree.nodeCapacity);

    // leafIndices, leafNodes, leafBoxes, leafCenters, binIndices
    size += bytes(i32, tree.rebuildCapacity);
    size += bytes(Node, tree.rebuildCapacity);
    size += bytes(AABB, tree.rebuildCapacity);
    size += bytes(Vec3, tree.rebuildCapacity);
    size += bytes(i32, tree.rebuildCapacity);

    return @intCast(size);
}

inline fn testCategory(categoryBits: u64, maskBits: u64, requireAllBits: bool) bool {
    return if (requireAllBits) (categoryBits & maskBits) == maskBits else (categoryBits & maskBits) != 0;
}

/// b3LoadNodeFlags: a relaxed atomic load while other threads may be marking nodes moved.
inline fn loadFlags(node: *const Node, comptime relaxed: bool) u32 {
    return if (relaxed) @atomicLoad(u32, &node.flagIndex, .monotonic) else node.flagIndex;
}

/// The first pair to pop: the root itself when it is a leaf, else its children.
inline fn rootPair(rootFlags: u32) u32 {
    return if (rootFlags & leaf_flag != 0) @as(u32, root) else rootFlags & index_mask;
}

/// (uint64_t)(uint32_t)node->shapeIndex
inline fn leafUserData(node: *const Node) u64 {
    return @as(u32, @bitCast(node.unnamed_0.shapeIndex));
}

/// The proxies when the view has them; never read otherwise.
inline fn viewProxies(view: *const View, comptime hasProxies: bool) [*]const Proxy {
    return if (hasProxies) view.proxies else undefined;
}

fn queryTreeView(
    view: *const View,
    aabb: AABB,
    maskBits: u64,
    requireAllBits: bool,
    callback: *const c.b3TreeQueryCallbackFcn,
    context: ?*anyopaque,
    comptime hasProxies: bool,
    comptime relaxed: bool,
) Stats {
    var result: Stats = .{};

    const nodes: [*]const Node = view.nodes;
    const proxies = viewProxies(view, hasProxies);

    const rootFlags = loadFlags(&nodes[root], relaxed);
    if (rootFlags == empty_flags) {
        return result;
    }

    var stack = uninit([stack_size]u32);
    var stackCount: usize = 1;
    stack[0] = rootPair(rootFlags);

    const boxv = loadAABBV(&aabb);

    while (stackCount > 0) {
        stackCount -= 1;
        const pair = stack[stackCount];
        result.nodeVisits += 1;

        inline for (0..2) |i| {
            const node = &nodes[pair + i];
            if (overlapNode(boxv, node)) {
                const flags = loadFlags(node, relaxed);
                if (flags & leaf_flag != 0) {
                    const proxyId: c_int = @intCast(flags & index_mask);
                    var userData = leafUserData(node);
                    const accept = if (hasProxies) blk: {
                        const proxy = &proxies[ix(proxyId)];
                        userData = proxy.userData;
                        break :blk testCategory(proxy.categoryBits, maskBits, requireAllBits);
                    } else true;

                    if (accept) {
                        const proceed = callback(proxyId, userData, context);
                        result.leafVisits += 1;

                        if (!proceed) {
                            return result;
                        }
                    }
                } else if (stackCount < stack_size - 1) {
                    stack[stackCount] = flags & index_mask;
                    stackCount += 1;
                } else {
                    base.assert(stackCount < stack_size - 1);
                }
            }
        }
    }

    return result;
}

inline fn distanceToNodeSqr(point: Vec3, node: *const Node) f32 {
    const r = c.b3Sub(point, c.b3Clamp(point, node.aabb.lowerBound, node.aabb.upperBound));
    return c.b3Dot(r, r);
}

const ClosestItem = struct {
    nodeIndex: c_int,
    distanceToNodeSqr: f32,
};

fn queryClosestTreeView(
    view: *const View,
    point: Vec3,
    maskBits: u64,
    requireAllBits: bool,
    callback: *const c.b3TreeQueryClosestCallbackFcn,
    context: ?*anyopaque,
    minDistanceSqr: *f32,
    comptime hasProxies: bool,
) Stats {
    var result: Stats = .{};

    if (c.b3IsEmptyNode(&view.nodes[root])) {
        return result;
    }

    const nodes: [*]const Node = view.nodes;
    const proxies = viewProxies(view, hasProxies);

    var minSqr = minDistanceSqr.*;
    var stack = uninit([stack_size]ClosestItem);
    var stackCount: usize = 0;

    const rootPairIndex = c.b3GetRootPair(nodes);
    const seed1: ClosestItem = .{
        .nodeIndex = rootPairIndex,
        .distanceToNodeSqr = distanceToNodeSqr(point, &nodes[ix(rootPairIndex)]),
    };

    if (rootPairIndex == root) {
        stack[0] = seed1;
        stackCount = 1;
    } else {
        const seed2: ClosestItem = .{
            .nodeIndex = rootPairIndex + 1,
            .distanceToNodeSqr = distanceToNodeSqr(point, &nodes[ix(rootPairIndex + 1)]),
        };

        // Ensure we iterate the closest child first as we pop off the stack
        if (seed2.distanceToNodeSqr < seed1.distanceToNodeSqr) {
            stack[0] = seed1;
            stack[1] = seed2;
        } else {
            stack[0] = seed2;
            stack[1] = seed1;
        }
        stackCount = 2;
    }

    while (stackCount > 0) {
        stackCount -= 1;
        const item = stack[stackCount];
        const node = &nodes[ix(item.nodeIndex)];
        result.nodeVisits += 1;

        if (item.distanceToNodeSqr >= minSqr) {
            continue;
        }

        if (c.b3IsLeaf(node)) {
            const proxyId = c.b3GetProxyId(node);
            var userData = leafUserData(node);
            if (hasProxies) {
                const proxy = &proxies[ix(proxyId)];
                if (!testCategory(proxy.categoryBits, maskBits, requireAllBits)) {
                    continue;
                }
                userData = proxy.userData;
            }

            // callback to user code with minimum distance squared so far and proxy id
            const dd = callback(minSqr, proxyId, userData, context);

            if (dd < minSqr) {
                minSqr = dd;
            }

            result.leafVisits += 1;
            continue;
        }

        if (stackCount + 2 > stack_size) {
            base.assert(stackCount + 2 <= stack_size);
            continue;
        }

        const pair = c.b3GetLeftChild(node);

        // Store the distance to node in the stack instead of recomputing after pop
        const item1: ClosestItem = .{
            .nodeIndex = pair,
            .distanceToNodeSqr = distanceToNodeSqr(point, &nodes[ix(pair)]),
        };

        const item2: ClosestItem = .{
            .nodeIndex = pair + 1,
            .distanceToNodeSqr = distanceToNodeSqr(point, &nodes[ix(pair + 1)]),
        };

        // Ensure we iterate the closest child first as we pop off the stack
        if (item2.distanceToNodeSqr < item1.distanceToNodeSqr) {
            stack[stackCount] = item1;
            stack[stackCount + 1] = item2;
        } else {
            stack[stackCount] = item2;
            stack[stackCount + 1] = item1;
        }
        stackCount += 2;
    }

    minDistanceSqr.* = minSqr;

    return result;
}

/// Survivors of one popped pair in the ray and box casts.
const Hits = struct {
    node: [2]*const Node,
    isLeaf: [2]bool,
    index: [2]u32,
    count: usize,
};

/// Both children of a popped pair are tested before either is followed, then the survivors
/// are ordered so the closer one is pushed last and narrows first. A box cast widens each
/// node by the box half extents `ev`; a ray does not.
inline fn castPair(nodes: [*]const Node, pair: u32, boxv: AABBV, pv1: V4, dv: V4, ev: V4, p1: Vec3, comptime widen: bool, comptime relaxed: bool) Hits {
    var hits = uninit(Hits);
    hits.count = 0;
    inline for (0..2) |i| {
        const node = &nodes[pair + i];
        if (overlapNode(boxv, node)) {
            const nodeAABB = node.aabb;
            const lower = if (widen) loadV(nodeAABB.lowerBound) - ev else loadV(nodeAABB.lowerBound);
            const upper = if (widen) loadV(nodeAABB.upperBound) + ev else loadV(nodeAABB.upperBound);
            if (testBoundsRayOverlap(lower, upper, pv1, dv)) {
                const flags = loadFlags(node, relaxed);
                hits.isLeaf[hits.count] = (flags & leaf_flag) != 0;
                hits.index[hits.count] = flags & index_mask;
                hits.node[hits.count] = node;
                hits.count += 1;
            }
        }
    }

    if (hits.count == 2 and !hits.isLeaf[0] and !hits.isLeaf[1]) {
        const center1 = c.b3AABB_Center(hits.node[0].aabb);
        const center2 = c.b3AABB_Center(hits.node[1].aabb);
        const d1 = c.b3DistanceSquared(center1, p1);
        const d2 = c.b3DistanceSquared(center2, p1);

        // Want to push the closest one last. Both have the same isLeaf, so they don't swap.
        if (d1 < d2) {
            std.mem.swap(*const Node, &hits.node[0], &hits.node[1]);
            std.mem.swap(u32, &hits.index[0], &hits.index[1]);
        }
    }
    return hits;
}

// A lot of optimization work went into this. The children of a popped pair are both tested
// before either is followed, then the survivors are ordered so the closer one narrows first.
fn rayCastTreeView(
    view: *const View,
    input: *const c.b3RayCastInput,
    maskBits: u64,
    requireAllBits: bool,
    callback: *const c.b3TreeRayCastCallbackFcn,
    context: ?*anyopaque,
    comptime hasProxies: bool,
    comptime relaxed: bool,
) Stats {
    var result: Stats = .{};

    const nodes: [*]const Node = view.nodes;
    const proxies = viewProxies(view, hasProxies);

    const rootFlags = loadFlags(&nodes[root], relaxed);
    if (rootFlags == empty_flags) {
        return result;
    }

    const p1 = input.origin;
    const d = input.translation;

    const pv1 = loadV(p1);
    const dv = loadV(d);

    var maxFraction = input.maxFraction;

    var p2 = c.b3MulAdd(p1, maxFraction, d);

    // Build a bounding box for the segment.
    var segmentAABB: AABB = .{ .lowerBound = c.b3Min(p1, p2), .upperBound = c.b3Max(p1, p2) };
    var boxv = loadAABBV(&segmentAABB);

    var stack = uninit([stack_size]u32);
    var stackCount: usize = 1;
    stack[0] = rootPair(rootFlags);

    var subInput = input.*;

    while (stackCount > 0) {
        stackCount -= 1;
        const pair = stack[stackCount];
        result.nodeVisits += 1;

        const hits = castPair(nodes, pair, boxv, pv1, dv, undefined, p1, false, relaxed);

        for (0..hits.count) |i| {
            if (hits.isLeaf[i]) {
                const proxyId: c_int = @intCast(hits.index[i]);
                var userData = leafUserData(hits.node[i]);
                if (hasProxies) {
                    const proxy = &proxies[hits.index[i]];
                    if (!testCategory(proxy.categoryBits, maskBits, requireAllBits)) {
                        continue;
                    }
                    userData = proxy.userData;
                }

                subInput.maxFraction = maxFraction;

                const value = callback(&subInput, proxyId, userData, context);
                result.leafVisits += 1;

                // The user may return -1 to indicate this shape should be skipped

                if (value == 0.0) {
                    // The client has terminated the ray cast.
                    return result;
                }

                if (0.0 < value and value <= maxFraction) {
                    // Update segment bounding box.
                    maxFraction = value;
                    p2 = c.b3MulAdd(p1, maxFraction, d);
                    segmentAABB.lowerBound = c.b3Min(p1, p2);
                    segmentAABB.upperBound = c.b3Max(p1, p2);
                    boxv = loadAABBV(&segmentAABB);
                }
            } else if (stackCount < stack_size - 1) {
                stack[stackCount] = hits.index[i];
                stackCount += 1;
            } else {
                base.assert(stackCount < stack_size - 1);
            }
        }
    }

    return result;
}

// Follows structure of ray cast with small tweaks to handle a swept box.
fn boxCastTreeView(
    view: *const View,
    input: *const c.b3BoxCastInput,
    maskBits: u64,
    requireAllBits: bool,
    callback: *const c.b3TreeBoxCastCallbackFcn,
    context: ?*anyopaque,
    comptime hasProxies: bool,
    comptime relaxed: bool,
) Stats {
    var result: Stats = .{};

    const nodes: [*]const Node = view.nodes;
    const proxies = viewProxies(view, hasProxies);

    const rootFlags = loadFlags(&nodes[root], relaxed);
    if (rootFlags == empty_flags) {
        return result;
    }

    // The caller folds the shape radius and the world origin into the box
    const originAABB = input.box;

    const p1 = c.b3AABB_Center(originAABB);
    const extension = c.b3AABB_Extents(originAABB);

    const d = input.translation;

    const pv1 = loadV(p1);
    const dv = loadV(d);
    const ev = loadV(extension);

    var maxFraction = input.maxFraction;

    // Build total box for the cast
    var t = c.b3MulSV(maxFraction, input.translation);
    var totalAABB: AABB = .{
        .lowerBound = c.b3Min(originAABB.lowerBound, c.b3Add(originAABB.lowerBound, t)),
        .upperBound = c.b3Max(originAABB.upperBound, c.b3Add(originAABB.upperBound, t)),
    };
    var boxv = loadAABBV(&totalAABB);

    var stack = uninit([stack_size]u32);
    var stackCount: usize = 1;
    stack[0] = rootPair(rootFlags);

    var subInput = input.*;

    while (stackCount > 0) {
        stackCount -= 1;
        const pair = stack[stackCount];
        result.nodeVisits += 1;

        // radius extension is added to the node in this case
        const hits = castPair(nodes, pair, boxv, pv1, dv, ev, p1, true, relaxed);

        for (0..hits.count) |i| {
            if (hits.isLeaf[i]) {
                const proxyId: c_int = @intCast(hits.index[i]);
                var userData = leafUserData(hits.node[i]);
                if (hasProxies) {
                    const proxy = &proxies[hits.index[i]];
                    if (!testCategory(proxy.categoryBits, maskBits, requireAllBits)) {
                        continue;
                    }
                    userData = proxy.userData;
                }

                subInput.maxFraction = maxFraction;

                const value = callback(&subInput, proxyId, userData, context);
                result.leafVisits += 1;

                if (value == 0.0) {
                    // The client has terminated the cast.
                    return result;
                }

                if (0.0 < value and value < maxFraction) {
                    maxFraction = value;
                    t = c.b3MulSV(maxFraction, input.translation);
                    totalAABB.lowerBound = c.b3Min(originAABB.lowerBound, c.b3Add(originAABB.lowerBound, t));
                    totalAABB.upperBound = c.b3Max(originAABB.upperBound, c.b3Add(originAABB.upperBound, t));
                    boxv = loadAABBV(&totalAABB);
                }
            } else if (stackCount < stack_size - 1) {
                stack[stackCount] = hits.index[i];
                stackCount += 1;
            } else {
                base.assert(stackCount < stack_size - 1);
            }
        }
    }

    return result;
}

fn queryDynamicTree(tree: *const Tree, aabb: AABB, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeQueryCallbackFcn, context: ?*anyopaque, comptime relaxed: bool) Stats {
    if (tree.proxyCount == 0) {
        return .{};
    }

    const view = c.b3MakeTreeView(tree);
    return queryTreeView(&view, aabb, maskBits, requireAllBits, callback, context, true, relaxed);
}

pub export fn b3DynamicTree_Query(tree: *const Tree, aabb: AABB, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeQueryCallbackFcn, context: ?*anyopaque) Stats {
    return queryDynamicTree(tree, aabb, maskBits, requireAllBits, callback, context, false);
}

pub export fn b3DynamicTree_QueryRelaxed(tree: *const Tree, aabb: AABB, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeQueryCallbackFcn, context: ?*anyopaque) Stats {
    return queryDynamicTree(tree, aabb, maskBits, requireAllBits, callback, context, true);
}

pub export fn b3DynamicTree_QueryClosest(tree: *const Tree, point: Vec3, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeQueryClosestCallbackFcn, context: ?*anyopaque, minDistanceSqr: *f32) Stats {
    if (tree.proxyCount == 0) {
        return .{};
    }

    const view = c.b3MakeTreeView(tree);
    return queryClosestTreeView(&view, point, maskBits, requireAllBits, callback, context, minDistanceSqr, true);
}

fn rayCastDynamicTree(tree: *const Tree, input: *const c.b3RayCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeRayCastCallbackFcn, context: ?*anyopaque, comptime relaxed: bool) Stats {
    if (tree.proxyCount == 0) {
        return .{};
    }

    const view = c.b3MakeTreeView(tree);
    return rayCastTreeView(&view, input, maskBits, requireAllBits, callback, context, true, relaxed);
}

pub export fn b3DynamicTree_RayCast(tree: *const Tree, input: *const c.b3RayCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeRayCastCallbackFcn, context: ?*anyopaque) Stats {
    return rayCastDynamicTree(tree, input, maskBits, requireAllBits, callback, context, false);
}

pub export fn b3DynamicTree_RayCastRelaxed(tree: *const Tree, input: *const c.b3RayCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeRayCastCallbackFcn, context: ?*anyopaque) Stats {
    return rayCastDynamicTree(tree, input, maskBits, requireAllBits, callback, context, true);
}

fn boxCastDynamicTree(tree: *const Tree, input: *const c.b3BoxCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeBoxCastCallbackFcn, context: ?*anyopaque, comptime relaxed: bool) Stats {
    if (tree.proxyCount == 0) {
        return .{};
    }

    const view = c.b3MakeTreeView(tree);
    return boxCastTreeView(&view, input, maskBits, requireAllBits, callback, context, true, relaxed);
}

pub export fn b3DynamicTree_BoxCast(tree: *const Tree, input: *const c.b3BoxCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeBoxCastCallbackFcn, context: ?*anyopaque) Stats {
    return boxCastDynamicTree(tree, input, maskBits, requireAllBits, callback, context, false);
}

pub export fn b3DynamicTree_BoxCastRelaxed(tree: *const Tree, input: *const c.b3BoxCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeBoxCastCallbackFcn, context: ?*anyopaque) Stats {
    return boxCastDynamicTree(tree, input, maskBits, requireAllBits, callback, context, true);
}

// A view with no proxies (a mesh or compound tree) reports the leaf shape index as user data.

pub export fn b3TreeView_Query(view: *const View, aabb: AABB, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeQueryCallbackFcn, context: ?*anyopaque) Stats {
    if (view.proxies == null) {
        return queryTreeView(view, aabb, maskBits, requireAllBits, callback, context, false, false);
    }

    return queryTreeView(view, aabb, maskBits, requireAllBits, callback, context, true, false);
}

pub export fn b3TreeView_QueryClosest(view: *const View, point: Vec3, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeQueryClosestCallbackFcn, context: ?*anyopaque, minDistanceSqr: *f32) Stats {
    if (view.proxies == null) {
        return queryClosestTreeView(view, point, maskBits, requireAllBits, callback, context, minDistanceSqr, false);
    }

    return queryClosestTreeView(view, point, maskBits, requireAllBits, callback, context, minDistanceSqr, true);
}

pub export fn b3TreeView_RayCast(view: *const View, input: *const c.b3RayCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeRayCastCallbackFcn, context: ?*anyopaque) Stats {
    if (view.proxies == null) {
        return rayCastTreeView(view, input, maskBits, requireAllBits, callback, context, false, false);
    }

    return rayCastTreeView(view, input, maskBits, requireAllBits, callback, context, true, false);
}

pub export fn b3TreeView_BoxCast(view: *const View, input: *const c.b3BoxCastInput, maskBits: u64, requireAllBits: bool, callback: *const c.b3TreeBoxCastCallbackFcn, context: ?*anyopaque) Stats {
    if (view.proxies == null) {
        return boxCastTreeView(view, input, maskBits, requireAllBits, callback, context, false, false);
    }

    return boxCastTreeView(view, input, maskBits, requireAllBits, callback, context, true, false);
}

// Median split heuristic
fn partitionMid(indices: [*]c_int, centers: [*]Vec3, count: c_int) c_int {
    // Handle trivial case
    if (count <= 2) {
        return @divTrunc(count, 2);
    }

    var lowerBound = centers[0];
    var upperBound = centers[0];

    for (centers[1..ix(count)]) |center| {
        lowerBound = c.b3Min(lowerBound, center);
        upperBound = c.b3Max(upperBound, center);
    }

    const d = c.b3Sub(upperBound, lowerBound);
    const center = c.b3MulSV(0.5, c.b3Add(lowerBound, upperBound));

    // Partition longest axis using the Hoare partition scheme
    // https://en.wikipedia.org/wiki/Quicksort
    // https://nicholasvadivelu.com/2021/01/11/array-partition/
    const left = if (d.x >= d.y and d.x >= d.z)
        hoarePartition("x", indices, centers, ix(count), center.x)
    else if (d.y >= d.z)
        hoarePartition("y", indices, centers, ix(count), center.y)
    else
        hoarePartition("z", indices, centers, ix(count), center.z);

    if (left > 0 and left < count) {
        return left;
    }

    return @divTrunc(count, 2);
}

/// The C's three per-axis copies of one loop: centers below the pivot go left.
inline fn hoarePartition(comptime axis: []const u8, indices: [*]c_int, centers: [*]Vec3, count: usize, pivot: f32) c_int {
    var left: usize = 0;
    var right: usize = count;
    while (left < right) {
        while (left < right and @field(centers[left], axis) < pivot) {
            left += 1;
        }

        while (left < right and @field(centers[right - 1], axis) >= pivot) {
            right -= 1;
        }

        if (left < right) {
            std.mem.swap(c_int, &indices[left], &indices[right - 1]);
            std.mem.swap(Vec3, &centers[left], &centers[right - 1]);
            left += 1;
            right -= 1;
        }
    }
    base.assert(left == right);
    return @intCast(left);
}

// Temporary data used to track the rebuild of a tree node.
const RebuildItem = struct {
    // Where this node is written and the pair its children go in.
    nodeIndex: c_int,
    pair: c_int,
    childCount: c_int,

    // Leaf indices
    startIndex: c_int,
    splitIndex: c_int,
    endIndex: c_int,
};

const CopyItem = struct {
    oldPair: c_int,
    newIndex: c_int,
};

// Bump allocate a pair of sibling nodes. Returns index to the first one.
fn bumpPair(tree: *Tree, parent: c_int) c_int {
    const pair = tree.nodeEnd;
    base.assert(pair + 2 <= tree.nodeCapacity);
    tree.nodeEnd += 2;
    tree.parents[ix(pair)] = parent;
    tree.parents[ix(pair + 1)] = parent;
    return pair;
}

inline fn setLeftChild(node: *Node, pair: c_int) void {
    node.flagIndex = (node.flagIndex & ~index_mask) | @as(u32, @intCast(pair));
}

// Copy a retained subtree from the old array into the rebuilt DFS array using
// a bump allocator.
fn copySubtree(tree: *Tree, subtreeRoot: Node, newIndex: c_int) void {
    const oldNodes: [*]const Node = tree.nodes;
    const newNodes: [*]Node = tree.swapNodes;
    const proxies: [*]Proxy = tree.proxies;

    var node = subtreeRoot;
    if (c.b3IsLeaf(&node)) {
        newNodes[ix(newIndex)] = node;
        proxies[ix(c.b3GetProxyId(&node))].node = newIndex;
        return;
    }

    var stack = uninit([stack_size]CopyItem);
    var stackCount: usize = 0;

    var oldPair = c.b3GetLeftChild(&node);
    var newPair = bumpPair(tree, newIndex);
    setLeftChild(&node, newPair);

    // Copy the subtree root. This can be a left or right sibling (even or odd).
    newNodes[ix(newIndex)] = node;

    while (true) {
        const pair = newNodes + ix(newPair);

        // Copy the siblings.
        pair[0] = oldNodes[ix(oldPair)];
        pair[1] = oldNodes[ix(oldPair) + 1];

        if (c.b3IsLeaf(&pair[1])) {
            // Hook up proxy on right sibling.
            proxies[ix(c.b3GetProxyId(&pair[1]))].node = newPair + 1;
        } else if (stackCount < stack_size) {
            // Push the left child of the right sibling.
            stack[stackCount] = .{ .oldPair = c.b3GetLeftChild(&pair[1]), .newIndex = newPair + 1 };
            stackCount += 1;
        } else {
            // todo fail gracefully if the stack runs out in release
            base.assert(stackCount < stack_size);
        }

        if (!c.b3IsLeaf(&pair[0])) {
            // Descend into left subtree.
            const leftIndex = newPair;
            oldPair = c.b3GetLeftChild(&pair[0]);
            newPair = bumpPair(tree, leftIndex);
            setLeftChild(&newNodes[ix(leftIndex)], newPair);
            continue;
        }

        // Hook up proxy on left sibling.
        proxies[ix(c.b3GetProxyId(&pair[0]))].node = newPair;

        if (stackCount == 0) {
            break;
        }

        // Descend a right subtree that was previously pushed.
        stackCount -= 1;
        const item = stack[stackCount];
        oldPair = item.oldPair;
        newPair = bumpPair(tree, item.newIndex);
        setLeftChild(&newNodes[ix(item.newIndex)], newPair);
    }
}

fn placeLeaf(tree: *Tree, leaf: Node, newIndex: c_int) void {
    if (c.b3IsLeaf(&leaf)) {
        tree.swapNodes[ix(newIndex)] = leaf;
        tree.proxies[ix(c.b3GetProxyId(&leaf))].node = newIndex;
    } else {
        copySubtree(tree, leaf, newIndex);
    }
}

fn buildTree(tree: *Tree, leafCount: c_int) void {
    const nodes: [*]Node = tree.swapNodes;
    const leaves: [*]const Node = tree.leafNodes;
    const leafIndices: [*]c_int = tree.leafIndices;
    const leafCenters: [*]Vec3 = tree.leafCenters;

    // Bump allocation into the swap nodes.
    tree.nodeEnd = 2;
    nodes[root + 1] = c.b3MakeEmptyNode();
    tree.parents[root] = null_index;
    tree.parents[root + 1] = null_index;

    if (leafCount == 1) {
        placeLeaf(tree, leaves[ix(leafIndices[0])], root);
        return;
    }

    var stack = uninit([stack_size]RebuildItem);
    var top: usize = 0;

    stack[0] = .{
        .nodeIndex = root,
        .pair = bumpPair(tree, root),
        .childCount = -1,
        .startIndex = 0,
        .endIndex = leafCount,
        .splitIndex = partitionMid(leafIndices, leafCenters, leafCount),
    };

    while (true) {
        const item = &stack[top];
        item.childCount += 1;

        if (item.childCount == 2) {
            // Both children written, so the parent node can be finalized.
            nodes[ix(item.nodeIndex)] = makeInternalNode(nodes, item.pair);
            if (top == 0) {
                break;
            }

            top -= 1;
            continue;
        }

        const slot = item.childCount;
        const startIndex = if (slot == 0) item.startIndex else item.splitIndex;
        const endIndex = if (slot == 0) item.splitIndex else item.endIndex;
        const count = endIndex - startIndex;
        base.assert(count > 0);

        const nodeIndex = item.pair + slot;
        if (count == 1) {
            placeLeaf(tree, leaves[ix(leafIndices[ix(startIndex)])], nodeIndex);
            continue;
        }

        // todo fail gracefully if the stack runs out in release
        base.assert(top < stack_size - 1);

        top += 1;
        stack[top] = .{
            .nodeIndex = nodeIndex,
            .pair = bumpPair(tree, nodeIndex),
            .childCount = -1,
            .startIndex = startIndex,
            .endIndex = endIndex,
            .splitIndex = startIndex + partitionMid(leafIndices + ix(startIndex), leafCenters + ix(startIndex), count),
        };
    }
}

// Rebuild the stale parts of the tree. The entire tree is put into DFS order. This makes
// refitting much faster. This is done async with threading, so the cost is hidden.
// Not safe to access tree during this operation.
pub export fn b3DynamicTree_Rebuild(tree: *Tree, fullBuild: bool) c_int {
    const proxyCount = tree.proxyCount;
    if (proxyCount == 0) {
        return 0;
    }

    // An unordered tree is rebuilt even when nothing moved, the sweep refit needs the order
    const nodes: [*]const Node = tree.nodes;
    const rootNode = &nodes[root];
    if (!fullBuild and !c.b3IsNodeMoved(rootNode) and tree.dfsOrdered) {
        return 0;
    }

    if (tree.swapNodes == null) {
        tree.swapNodes = allocZero(Node, tree.nodeCapacity);
    }

    if (proxyCount > tree.rebuildCapacity) {
        const oldCapacity = tree.rebuildCapacity;
        const newCapacity = proxyCount + @divTrunc(proxyCount, 2);

        free(i32, tree.leafIndices, oldCapacity);
        tree.leafIndices = alloc(i32, newCapacity);

        free(Node, tree.leafNodes, oldCapacity);
        tree.leafNodes = alloc(Node, newCapacity);

        free(Vec3, tree.leafCenters, oldCapacity);
        tree.leafCenters = alloc(Vec3, newCapacity);

        tree.rebuildCapacity = newCapacity;
    }

    const leafIndices: [*]c_int = tree.leafIndices;
    const leaves: [*]Node = tree.leafNodes;
    const leafCenters: [*]Vec3 = tree.leafCenters;

    // Gather build leaves. A marked internal node is descended and abandoned in the old array.
    // Everything else is a build leaf, kept subtrees included. A leaf root, or an unmarked root
    // on an unordered array, is the one build leaf.
    var leafCount: usize = 0;
    var stack = uninit([stack_size]c_int);
    var stackCount: usize = 0;
    if (!c.b3IsLeaf(rootNode) and (fullBuild or c.b3IsNodeMoved(rootNode))) {
        stack[0] = c.b3GetLeftChild(rootNode);
        stackCount = 1;
    } else {
        var node = rootNode.*;
        if (!fullBuild) {
            node.flagIndex &= ~moved_flag;
        }
        leafIndices[0] = 0;
        leaves[0] = node;
        leafCenters[0] = c.b3AABB_Center(node.aabb);
        leafCount = 1;
    }

    while (stackCount > 0) {
        stackCount -= 1;
        const pair = ix(stack[stackCount]);
        for (nodes[pair .. pair + 2]) |sibling| {
            var node = sibling;
            if (!c.b3IsLeaf(&node) and (fullBuild or c.b3IsNodeMoved(&node))) {
                // todo fail gracefully if the stack runs out in release
                base.assert(stackCount < stack_size);
                stack[stackCount] = c.b3GetLeftChild(&node);
                stackCount += 1;
                continue;
            }

            if (!fullBuild) {
                node.flagIndex &= ~moved_flag;
            }
            leafIndices[leafCount] = @intCast(leafCount);
            leaves[leafCount] = node;
            leafCenters[leafCount] = c.b3AABB_Center(node.aabb);
            leafCount += 1;
        }
    }

    base.assert(0 < leafCount and leafCount <= proxyCount);

    buildTree(tree, @intCast(leafCount));

    // The spare is now the tree and the old array is the spare. The build is dense, so the
    // stale tail of the old array sits above the end and is never read.
    std.mem.swap([*c]Node, &tree.nodes, &tree.swapNodes);
    tree.pairFreeList = null_index;
    tree.dfsOrdered = true;

    b3DynamicTree_Validate(tree);
    if (!fullBuild) {
        b3DynamicTree_ValidateNoMoved(tree);
    }

    return @intCast(leafCount);
}

// Set the moved flag on the ancestors of the proxy. Serial use case.
pub export fn b3DynamicTree_MarkProxyMovedSerial(tree: *Tree, proxyId: c_int) void {
    if (validation) base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);

    const nodes: [*]Node = tree.nodes;
    const parents: [*]const i32 = tree.parents;

    var index = tree.proxies[ix(proxyId)].node;
    if (validation) base.assert(0 <= index and index < tree.nodeEnd and c.b3IsLeaf(&nodes[ix(index)]));

    while (index != null_index) {
        nodes[ix(index)].flagIndex |= moved_flag;
        index = parents[ix(index)];
    }
}

// Update a proxy AABB and flag the ancestors as moved. Thread-safe using atomics.
pub export fn b3DynamicTree_MarkProxyMoved(tree: *Tree, proxyId: c_int, aabb: AABB) void {
    if (validation) base.assert(0 <= proxyId and proxyId < tree.proxyCapacity);

    const nodes: [*]Node = tree.nodes;
    const parents: [*]const i32 = tree.parents;

    var index = tree.proxies[ix(proxyId)].node;
    if (validation) base.assert(0 <= index and index < tree.nodeEnd);

    var node = &nodes[ix(index)];
    if (validation) {
        base.assert(c.b3IsLeaf(node));
        base.assert(!c.b3AABB_Contains(node.aabb, aabb));
    }

    // This is not raced since it is the leaf.
    node.aabb = aabb;
    node.flagIndex |= moved_flag;

    index = parents[ix(index)];
    while (index != null_index) {
        node = &nodes[ix(index)];

        // Read first to avoid the FetchOr if possible.
        if (@atomicLoad(u32, &node.flagIndex, .monotonic) & moved_flag != 0) {
            break;
        }

        const previousFlags = @atomicRmw(u32, &node.flagIndex, .Or, moved_flag, .seq_cst);
        if (previousFlags & moved_flag != 0) {
            // Ancestor already visited.
            break;
        }

        index = parents[ix(index)];
    }
}

// Clear the moved flags from the entire tree.
pub export fn b3DynamicTree_ClearMoved(tree: *Tree) void {
    const nodes: [*]Node = tree.nodes;

    const rootNode = &nodes[root];
    if (!c.b3IsNodeMoved(rootNode)) {
        return;
    }

    @atomicStore(u32, &rootNode.flagIndex, rootNode.flagIndex & ~moved_flag, .monotonic);
    if (c.b3IsLeaf(rootNode)) {
        return;
    }

    var stack = uninit([stack_size]u32);
    var stackCount: usize = 1;
    stack[0] = @intCast(c.b3GetLeftChild(rootNode));

    while (stackCount > 0) {
        stackCount -= 1;
        const pair = stack[stackCount];
        for (nodes[pair .. pair + 2]) |*node| {
            if (node.flagIndex & moved_flag != 0) {
                @atomicStore(u32, &node.flagIndex, node.flagIndex & ~moved_flag, .monotonic);
                if (!c.b3IsLeaf(node)) {
                    if (stackCount < stack_size) {
                        stack[stackCount] = @intCast(c.b3GetLeftChild(node));
                        stackCount += 1;
                    } else {
                        // Bad stuff will happen if the moved flags don't get cleared.
                        base.assert(stackCount < stack_size);
                    }
                }
            }
        }
    }
}

pub export fn b3DynamicTree_GatherMovedProxies(tree: *const Tree, proxyIds: [*]c_int) c_int {
    const nodes: [*]const Node = tree.nodes;
    const rootNode = &nodes[root];
    if (!c.b3IsNodeMoved(rootNode)) {
        return 0;
    }

    if (c.b3IsLeaf(rootNode)) {
        proxyIds[0] = c.b3GetProxyId(rootNode);
        return 1;
    }

    var count: usize = 0;
    var stack = uninit([stack_size]u32);
    var stackCount: usize = 1;
    stack[0] = @intCast(c.b3GetLeftChild(rootNode));

    while (stackCount > 0) {
        stackCount -= 1;
        const pair = stack[stackCount];
        for (nodes[pair .. pair + 2]) |*node| {
            if (!c.b3IsNodeMoved(node)) {
                continue;
            }

            if (c.b3IsLeaf(node)) {
                proxyIds[count] = c.b3GetProxyId(node);
                count += 1;
            } else if (stackCount < stack_size) {
                stack[stackCount] = @intCast(c.b3GetLeftChild(node));
                stackCount += 1;
            } else {
                base.assert(stackCount < stack_size);
            }
        }
    }

    return @intCast(count);
}

// Slow refit for unit tests.
fn refitSubtree(nodes: [*]Node, rootIndex: c_int) void {
    const rootNode = &nodes[ix(rootIndex)];
    if (c.b3IsLeaf(rootNode) or !c.b3IsNodeMoved(rootNode)) {
        return;
    }

    // Negative entries indicate deferred unions. A parent is pushed before its children so the
    // LIFO order guarantees both children are finished when the union runs.
    var stack = uninit([stack_size]c_int);
    // ~0 == -1
    stack[0] = ~rootIndex;
    stack[1] = c.b3GetLeftChild(rootNode);
    stack[2] = c.b3GetLeftChild(rootNode) + 1;
    var stackCount: usize = 3;

    while (stackCount > 0) {
        stackCount -= 1;
        const item = stack[stackCount];
        if (item < 0) {
            const node = &nodes[ix(~item)];
            const pair = ix(c.b3GetLeftChild(node));
            node.aabb = unionV(nodes[pair].aabb, nodes[pair + 1].aabb);
            continue;
        }

        const node = &nodes[ix(item)];
        if (c.b3IsLeaf(node) or !c.b3IsNodeMoved(node)) {
            continue;
        }

        if (stackCount + 3 <= stack_size) {
            const pair = c.b3GetLeftChild(node);
            stack[stackCount] = ~item;
            stack[stackCount + 1] = pair;
            stack[stackCount + 2] = pair + 1;
            stackCount += 3;
        } else {
            base.assert(stackCount + 3 <= stack_size);
        }
    }
}

pub export fn b3DynamicTree_Refit(tree: *Tree) void {
    if (!c.b3HasTreeMoved(tree)) {
        return;
    }

    const nodes: [*]Node = tree.nodes;

    if (!tree.dfsOrdered) {
        // This only happens in unit tests.
        refitSubtree(nodes, root);
        return;
    }

    var pair: c_int = tree.nodeEnd - 2;
    while (pair >= 0) : (pair -= 2) {
        const node = nodes + ix(pair);
        const flags1 = node[0].flagIndex;
        const flags2 = node[1].flagIndex;

        // Did either move?
        if (((flags1 | flags2) & moved_flag) == 0) {
            continue;
        }

        // Is the node internal and moved?
        const refit1 = (flags1 & (leaf_flag | moved_flag)) == moved_flag;
        const refit2 = (flags2 & (leaf_flag | moved_flag)) == moved_flag;

        // If the node needs a refit then get the child index. Otherwise use a valid dummy index.
        // The store function won't actually modify the node at the dummy index. This
        // avoids an unpredictable branch. SIMD FTW.
        const children1: usize = if (refit1) flags1 & index_mask else ix(pair);
        const children2: usize = if (refit2) flags2 & index_mask else ix(pair);

        // Conditionally store the union.
        storeAABBV(&node[0].aabb, unionPairV(nodes + children1), refit1);
        storeAABBV(&node[1].aabb, unionPairV(nodes + children2), refit2);
    }
}

pub export fn b3DynamicTree_Save(tree: *const Tree, fileName: [*:0]const u8) void {
    if (tree.nodes == null or tree.parents == null or tree.proxies == null) {
        return;
    }

    const file = c.fopen(fileName, "wb");
    if (file == null) {
        return;
    }

    // Copy to allow setting some fields to zero
    var temp = tree.*;

    // Zero pointers and temp data
    temp.nodes = null;
    temp.parents = null;
    temp.proxies = null;
    temp.swapNodes = null;
    temp.leafIndices = null;
    temp.leafNodes = null;
    temp.leafBoxes = null;
    temp.leafCenters = null;
    temp.binIndices = null;
    temp.rebuildCapacity = 0;

    temp.nodeCapacity = tree.nodeEnd;

    _ = c.fwrite(&temp, @sizeOf(Tree), 1, file);

    if (tree.nodeEnd > 0) {
        _ = c.fwrite(tree.nodes, @sizeOf(Node), ix(tree.nodeEnd), file);
        _ = c.fwrite(tree.parents, @sizeOf(i32), ix(tree.nodeEnd), file);
    }

    if (tree.proxyCapacity > 0) {
        _ = c.fwrite(tree.proxies, @sizeOf(Proxy), ix(tree.proxyCapacity), file);
    }

    _ = c.fclose(file);
}

pub export fn b3DynamicTree_Load(fileName: [*:0]const u8, scale: f32) Tree {
    var tree = std.mem.zeroes(Tree);

    const file = c.fopen(fileName, "rb");
    if (file == null) {
        return tree;
    }

    if (c.fread(&tree, @sizeOf(Tree), 1, file) != 1 or tree.version != c.B3_DYNAMIC_TREE_VERSION) {
        _ = c.fclose(file);
        return std.mem.zeroes(Tree);
    }

    tree.nodes = null;
    tree.parents = null;
    tree.proxies = null;
    tree.swapNodes = null;
    tree.leafIndices = null;
    tree.leafNodes = null;
    tree.leafBoxes = null;
    tree.leafCenters = null;
    tree.binIndices = null;
    tree.rebuildCapacity = 0;

    var ok = tree.nodeCapacity >= 2 and tree.proxyCapacity >= 1 and (tree.nodeEnd & 1) == 0 and tree.nodeEnd >= 2 and
        tree.nodeEnd <= tree.nodeCapacity;

    if (ok) {
        tree.nodes = alloc(Node, tree.nodeCapacity);
        tree.parents = alloc(i32, tree.nodeCapacity);
        tree.proxies = alloc(Proxy, tree.proxyCapacity);

        ok = c.fread(tree.nodes, @sizeOf(Node), ix(tree.nodeCapacity), file) == ix(tree.nodeCapacity);
        ok = ok and c.fread(tree.parents, @sizeOf(i32), ix(tree.nodeCapacity), file) == ix(tree.nodeCapacity);
        ok = ok and c.fread(tree.proxies, @sizeOf(Proxy), ix(tree.proxyCapacity), file) == ix(tree.proxyCapacity);

        // Only freed once allocated: a corrupt header's capacities never reach b3Free.
        if (!ok) {
            free(Node, tree.nodes, tree.nodeCapacity);
            free(i32, tree.parents, tree.nodeCapacity);
            free(Proxy, tree.proxies, tree.proxyCapacity);
        }
    }

    if (!ok) {
        _ = c.fclose(file);
        return std.mem.zeroes(Tree);
    }

    // An empty node has infinite bounds, so the scale has to skip it.
    const nodes: [*]Node = tree.nodes;
    for (nodes[0..ix(tree.nodeEnd)]) |*node| {
        if (c.b3IsEmptyNode(node)) {
            continue;
        }

        node.aabb.lowerBound = c.b3MulSV(scale, node.aabb.lowerBound);
        node.aabb.upperBound = c.b3MulSV(scale, node.aabb.upperBound);
    }

    _ = c.fclose(file);

    return tree;
}
