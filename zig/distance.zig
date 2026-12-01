//! Port of src/distance.c: GJK distance, shape cast and time of impact.
//! B3_VALIDATE checks are not ported: B3_ENABLE_VALIDATION is 0 with NDEBUG.
// Dirk Gregorius contributed portions of this code
const std = @import("std");
const base = @import("base.zig");
const c = base.c;
const Vec3 = c.b3Vec3;
const Quat = c.b3Quat;
const Transform = c.b3Transform;
const Simplex = c.b3Simplex;
const SimplexVertex = c.b3SimplexVertex;
const SimplexCache = c.b3SimplexCache;
const ShapeProxy = c.b3ShapeProxy;
const Sweep = c.b3Sweep;

const max_simplex_vertices = 4;
const max_gjk_iterations = 32;

/// B3_LINEAR_SLOP: a runtime call in C, so translate-c cannot make it a const.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

/// proxy->points[index], indexed with the C int.
fn proxyPoint(proxy: *const ShapeProxy, index: c_int) Vec3 {
    return proxy.points[@intCast(index)];
}

/// The body b3GetProxySupport and b3GetPointSupport share in the C.
fn support(points: [*]const Vec3, count: c_int, axis: Vec3) c_int {
    // We move the first vertex into the origin for improved precision.
    // This is necessary since we don't have shape transforms and
    // vertices can potentially be far away from the origin (large).
    const origin = points[0];
    var maxIndex: c_int = 0;
    var maxProjection: f32 = 0.0;

    var index: c_int = 1;
    while (index < count) : (index += 1) {
        // We subtract the first vertex since we are shifting into the origin.
        const projection = c.b3Dot(axis, c.b3Sub(points[@intCast(index)], origin));
        if (projection > maxProjection) {
            maxIndex = index;
            maxProjection = projection;
        }
    }

    return maxIndex;
}

pub export fn b3GetProxySupport(proxy: *const ShapeProxy, axis: Vec3) c_int {
    base.assert(proxy.count > 0);
    base.assert(proxy.points != null);
    return support(proxy.points, proxy.count, axis);
}

pub export fn b3GetPointSupport(points: [*]const Vec3, count: c_int, axis: Vec3) c_int {
    base.assert(count > 0);
    return support(points, count, axis);
}

/// Barycentric numerators of the origin on edge ab. Last element is divisor.
fn barycentricEdge(a: Vec3, b: Vec3) [3]f32 {
    const ab = c.b3Sub(b, a);
    const divisor = c.b3Dot(ab, ab);
    return .{ c.b3Dot(b, ab), -c.b3Dot(a, ab), divisor };
}

/// Barycentric numerators of the origin on triangle abc. Last element is divisor.
fn barycentricTri(a: Vec3, b: Vec3, cc: Vec3) [4]f32 {
    const ab = c.b3Sub(b, a);
    const ac = c.b3Sub(cc, a);

    const bXC = c.b3Cross(b, cc);
    const cXA = c.b3Cross(cc, a);
    const aXB = c.b3Cross(a, b);

    const abXAc = c.b3Cross(ab, ac);

    const divisor = c.b3Dot(abXAc, abXAc);
    return .{ c.b3Dot(bXC, abXAc), c.b3Dot(cXA, abXAc), c.b3Dot(aXB, abXAc), divisor };
}

/// Barycentric numerators of the origin in tetrahedron abcd. Last element is
/// divisor (forced to be positive).
fn barycentricTet(a: Vec3, b: Vec3, cc: Vec3, d: Vec3) [5]f32 {
    const ab = c.b3Sub(b, a);
    const ac = c.b3Sub(cc, a);
    const ad = c.b3Sub(d, a);

    const divisor = c.b3ScalarTripleProduct(ab, ac, ad);

    const sign: f32 = if (divisor < 0.0) -1.0 else 1.0;
    return .{
        sign * c.b3ScalarTripleProduct(b, cc, d),
        sign * c.b3ScalarTripleProduct(a, d, cc),
        sign * c.b3ScalarTripleProduct(a, b, d),
        sign * c.b3ScalarTripleProduct(a, cc, b),
        sign * divisor,
    };
}

fn getMetric(simplex: *const Simplex) f32 {
    base.assert(1 <= simplex.count and simplex.count <= 4);
    const vertices = &simplex.vertices;

    switch (simplex.count) {
        1 => return 0.0,
        2 => return c.b3Distance(vertices[0].w, vertices[1].w),
        3 => {
            const a = vertices[0].w;
            const b = vertices[1].w;
            const cc = vertices[2].w;
            return c.b3Length(c.b3Cross(c.b3Sub(b, a), c.b3Sub(cc, a))) / 2.0;
        },
        4 => {
            const a = vertices[0].w;
            const b = vertices[1].w;
            const cc = vertices[2].w;
            const d = vertices[3].w;
            return c.b3ScalarTripleProduct(c.b3Sub(b, a), c.b3Sub(cc, a), c.b3Sub(d, a)) / 6.0;
        },
        else => {
            base.assert(false); // Should never get here!
            return 0.0;
        },
    }
}

fn writeCache(cache: *SimplexCache, simplex: *const Simplex) void {
    const count: usize = @intCast(simplex.count);
    cache.metric = getMetric(simplex);
    cache.count = @intCast(count);
    for (simplex.vertices[0..count], 0..) |vertex, index| {
        cache.indexA[index] = @intCast(vertex.indexA);
        cache.indexB[index] = @intCast(vertex.indexB);
    }
}

/// Reduce simplex to one vertex.
fn reduceToVertex(simplex: *Simplex, vertex: SimplexVertex) bool {
    simplex.count = 1;
    simplex.vertices[0] = vertex;
    simplex.vertices[0].a = 1.0;
    return true;
}

/// Reduce simplex to `vertices`, normalizing the barycentric numerators w by
/// their divisor w[n]. The C's repeated region blocks, in their order.
fn reduce(simplex: *Simplex, comptime n: usize, vertices: [n]SimplexVertex, w: [n + 1]f32) bool {
    simplex.count = n;
    for (vertices, 0..) |vertex, i| simplex.vertices[i] = vertex;

    // Normalize
    const divisor = w[n];
    if (divisor <= 0.0) return false;

    for (0..n) |i| simplex.vertices[i].a = w[i] / divisor;
    return true;
}

fn solveSimplex2(simplex: *Simplex) bool {
    const vs = &simplex.vertices;
    base.assert(simplex.count == 2);

    const a = vs[0].w;
    const b = vs[1].w;
    const ab = c.b3Sub(b, a);

    // Last element is divisor
    const divisor = c.b3Dot(ab, ab);

    const u = c.b3Dot(b, ab);
    const v = -c.b3Dot(a, ab);

    // V( A )
    if (v <= 0.0) {
        // Reduce simplex
        simplex.count = 1;
        vs[0].a = 1.0;
        return true;
    }

    // V( B )
    if (u <= 0.0) {
        // Reduce simplex
        simplex.count = 1;
        vs[0] = vs[1];
        vs[0].a = 1.0;
        return true;
    }

    // Edge region
    if (divisor <= 0.0) return false;

    // VR( AB )
    const denominator = 1.0 / divisor;
    vs[0].a = denominator * u;
    vs[1].a = denominator * v;

    return true;
}

fn solveSimplex3(simplex: *Simplex) bool {
    base.assert(simplex.count == 3);

    // Get simplex (be aware of aliasing here!)
    const v1 = simplex.vertices[0];
    const v2 = simplex.vertices[1];
    const v3 = simplex.vertices[2];

    // Vertex regions
    const wAB = barycentricEdge(v1.w, v2.w);
    const wBC = barycentricEdge(v2.w, v3.w);
    const wCA = barycentricEdge(v3.w, v1.w);

    // VR( A )
    if (wAB[1] <= 0.0 and wCA[0] <= 0.0) return reduceToVertex(simplex, v1);

    // VR( B )
    if (wBC[1] <= 0.0 and wAB[0] <= 0.0) return reduceToVertex(simplex, v2);

    // VR( C )
    if (wCA[1] <= 0.0 and wBC[0] <= 0.0) return reduceToVertex(simplex, v3);

    // Edge regions
    const wABC = barycentricTri(v1.w, v2.w, v3.w);

    // VR( AB )
    if (wABC[2] <= 0.0 and wAB[0] > 0.0 and wAB[1] > 0.0) return reduce(simplex, 2, .{ v1, v2 }, wAB);

    // VR( BC )
    if (wABC[0] <= 0.0 and wBC[0] > 0.0 and wBC[1] > 0.0) return reduce(simplex, 2, .{ v2, v3 }, wBC);

    // VR( CA )
    if (wABC[1] <= 0.0 and wCA[0] > 0.0 and wCA[1] > 0.0) return reduce(simplex, 2, .{ v3, v1 }, wCA);

    // Face region: VR( ABC )
    return reduce(simplex, 3, .{ v1, v2, v3 }, wABC);
}

fn solveSimplex4(simplex: *Simplex) bool {
    // Get simplex (be aware of aliasing here!)
    base.assert(simplex.count == 4);
    const vertexA = simplex.vertices[0];
    const vertexB = simplex.vertices[1];
    const vertexC = simplex.vertices[2];
    const vertexD = simplex.vertices[3];

    // Vertex region
    const wAB = barycentricEdge(vertexA.w, vertexB.w);
    const wAC = barycentricEdge(vertexA.w, vertexC.w);
    const wAD = barycentricEdge(vertexA.w, vertexD.w);
    const wBC = barycentricEdge(vertexB.w, vertexC.w);
    const wCD = barycentricEdge(vertexC.w, vertexD.w);
    const wDB = barycentricEdge(vertexD.w, vertexB.w);

    // VR( A )
    if (wAB[1] <= 0.0 and wAC[1] <= 0.0 and wAD[1] <= 0.0) return reduceToVertex(simplex, vertexA);

    // VR( B )
    if (wAB[0] <= 0.0 and wDB[0] <= 0.0 and wBC[1] <= 0.0) return reduceToVertex(simplex, vertexB);

    // VR( C )
    if (wAC[0] <= 0.0 and wBC[0] <= 0.0 and wCD[1] <= 0.0) return reduceToVertex(simplex, vertexC);

    // VR( D )
    if (wAD[0] <= 0.0 and wCD[0] <= 0.0 and wDB[1] <= 0.0) return reduceToVertex(simplex, vertexD);

    // Edge region
    const wACB = barycentricTri(vertexA.w, vertexC.w, vertexB.w);
    const wABD = barycentricTri(vertexA.w, vertexB.w, vertexD.w);
    const wADC = barycentricTri(vertexA.w, vertexD.w, vertexC.w);
    const wBCD = barycentricTri(vertexB.w, vertexC.w, vertexD.w);

    // VR( AB )
    if (wABD[2] <= 0.0 and wACB[1] <= 0.0 and wAB[0] > 0.0 and wAB[1] > 0.0) return reduce(simplex, 2, .{ vertexA, vertexB }, wAB);

    // VR( AC )
    if (wACB[2] <= 0.0 and wADC[1] <= 0.0 and wAC[0] > 0.0 and wAC[1] > 0.0) return reduce(simplex, 2, .{ vertexA, vertexC }, wAC);

    // VR( AD )
    if (wADC[2] <= 0.0 and wABD[1] <= 0.0 and wAD[0] > 0.0 and wAD[1] > 0.0) return reduce(simplex, 2, .{ vertexA, vertexD }, wAD);

    // VR( BC )
    if (wACB[0] <= 0.0 and wBCD[2] <= 0.0 and wBC[0] > 0.0 and wBC[1] > 0.0) return reduce(simplex, 2, .{ vertexB, vertexC }, wBC);

    // VR( CD )
    if (wADC[0] <= 0.0 and wBCD[0] <= 0.0 and wCD[0] > 0.0 and wCD[1] > 0.0) return reduce(simplex, 2, .{ vertexC, vertexD }, wCD);

    // VR( DB )
    if (wABD[0] <= 0.0 and wBCD[1] <= 0.0 and wDB[0] > 0.0 and wDB[1] > 0.0) return reduce(simplex, 2, .{ vertexD, vertexB }, wDB);

    // Face regions
    const wABCD = barycentricTet(vertexA.w, vertexB.w, vertexC.w, vertexD.w);

    // VR( ACB )
    if (wABCD[3] < 0.0 and wACB[0] > 0.0 and wACB[1] > 0.0 and wACB[2] > 0.0) return reduce(simplex, 3, .{ vertexA, vertexC, vertexB }, wACB);

    // VR( ABD )
    if (wABCD[2] < 0.0 and wABD[0] > 0.0 and wABD[1] > 0.0 and wABD[2] > 0.0) return reduce(simplex, 3, .{ vertexA, vertexB, vertexD }, wABD);

    // VR( ADC )
    if (wABCD[1] < 0.0 and wADC[0] > 0.0 and wADC[1] > 0.0 and wADC[2] > 0.0) return reduce(simplex, 3, .{ vertexA, vertexD, vertexC }, wADC);

    // VR( BCD )
    if (wABCD[0] < 0.0 and wBCD[0] > 0.0 and wBCD[1] > 0.0 and wBCD[2] > 0.0) return reduce(simplex, 3, .{ vertexB, vertexC, vertexD }, wBCD);

    // *** Inside tetrahedron ***: VR( ABCD )
    return reduce(simplex, 4, .{ vertexA, vertexB, vertexC, vertexD }, wABCD);
}

const WitnessPoints = struct { a: Vec3, b: Vec3 };

fn computeWitnessPoints(simplex: *const Simplex) WitnessPoints {
    const vs = &simplex.vertices;
    base.assert(1 <= simplex.count and simplex.count <= 4);

    switch (simplex.count) {
        1 => return .{ .a = vs[0].wA, .b = vs[0].wB },
        2 => return .{
            .a = c.b3Blend2(vs[0].a, vs[0].wA, vs[1].a, vs[1].wA),
            .b = c.b3Blend2(vs[0].a, vs[0].wB, vs[1].a, vs[1].wB),
        },
        3 => return .{
            .a = c.b3Blend3(vs[0].a, vs[0].wA, vs[1].a, vs[1].wA, vs[2].a, vs[2].wA),
            .b = c.b3Blend3(vs[0].a, vs[0].wB, vs[1].a, vs[1].wB, vs[2].a, vs[2].wB),
        },
        4 => {
            // Force identical points and *zero* distance
            const sum = c.b3Add(c.b3Blend2(vs[0].a, vs[0].wA, vs[1].a, vs[1].wA), c.b3Blend2(vs[2].a, vs[2].wA, vs[3].a, vs[3].wA));
            return .{ .a = sum, .b = sum };
        },
        else => {
            // Should never get here! The C leaves the points uninitialized.
            base.assert(false);
            return .{ .a = c.b3Vec3_zero, .b = c.b3Vec3_zero };
        },
    }
}

pub export fn b3ShapeDistance(input: *const c.b3DistanceInput, cache: *SimplexCache, simplexes: [*c]Simplex, simplexCapacity: c_int) c.b3DistanceOutput {
    // The query runs in frame A using the relative pose of B in A.
    const xf = input.transform;

    // Use matrices for faster math
    const m = c.b3MakeMatrixFromQuat(xf.q);
    const mt = c.b3Transpose(m);

    const proxyA = &input.proxyA;
    const proxyB = &input.proxyB;

    // Compute initial simplex from cache
    base.assert(cache.count <= max_simplex_vertices);

    var simplex: Simplex = .{};
    const vs = &simplex.vertices;

    simplex.count = cache.count;
    for (0..cache.count) |i| {
        const index1: c_int = cache.indexA[i];
        const index2: c_int = cache.indexB[i];

        base.assert(0 <= index1 and index1 < proxyA.count);
        base.assert(0 <= index2 and index2 < proxyB.count);

        const vertex1 = proxyPoint(proxyA, index1);
        const vertex2 = c.b3Add(c.b3MulMV(m, proxyPoint(proxyB, index2)), xf.p);

        vs[i] = .{ .indexA = index1, .indexB = index2, .wA = vertex1, .wB = vertex2, .w = c.b3Sub(vertex2, vertex1), .a = 0.0 };
    }

    // Compute the new simplex metric, if it is substantially
    // different than the old metric flush the simplex.
    if (simplex.count > 0) {
        const metric1 = cache.metric;
        const metric2 = getMetric(&simplex);

        // todo the tetrahedron metric can be negative
        if (2.0 * metric1 < metric2 or metric2 < 0.5 * metric1 or metric2 < std.math.floatEps(f32)) {
            // Flush the simplex
            simplex.count = 0;
        }
    }

    // If the cache is invalid or empty
    if (simplex.count == 0) {
        const vertex1 = proxyA.points[0];
        const vertex2 = c.b3Add(c.b3MulMV(m, proxyB.points[0]), xf.p);

        simplex.count = 1;
        vs[0] = .{ .indexA = 0, .indexB = 0, .wA = vertex1, .wB = vertex2, .w = c.b3Sub(vertex2, vertex1), .a = 0.0 };
    }

    var backup: Simplex = .{};

    var simplexIndex: c_int = 0;
    if (simplexes != null and simplexIndex < simplexCapacity) {
        simplexes[@intCast(simplexIndex)] = simplex;
        simplexIndex += 1;
    }

    var distanceOutput: c.b3DistanceOutput = .{};

    // Keep track of squared distance
    var distanceSq = std.math.floatMax(f32);

    var normal = c.b3Vec3_zero;

    // Run GJK
    var iteration: c_int = 0;
    while (iteration < max_gjk_iterations) : (iteration += 1) {
        // Solve simplex
        const solved = switch (simplex.count) {
            1 => blk: {
                vs[0].a = 1.0;
                break :blk true;
            },
            2 => solveSimplex2(&simplex),
            3 => solveSimplex3(&simplex),
            4 => solveSimplex4(&simplex),
            else => blk: {
                base.assert(false); // Should never get here!
                break :blk false;
            },
        };

        if (solved == false) {
            // No progress - reconstruct last simplex
            base.assert(backup.count != 0);
            simplex = backup;
            break;
        }

        if (simplexes != null and simplexIndex < simplexCapacity) {
            simplexes[@intCast(simplexIndex)] = simplex;
            simplexIndex += 1;
            distanceOutput.iterations = iteration;
            distanceOutput.simplexCount = simplexIndex;
        }

        if (simplex.count == max_simplex_vertices) {
            // Overlap
            const witness = computeWitnessPoints(&simplex);
            distanceOutput.pointA = witness.a;
            distanceOutput.pointB = witness.b;
            distanceOutput.normal = c.b3Vec3_zero;
            distanceOutput.distance = 0.0;
            distanceOutput.iterations = iteration;
            distanceOutput.simplexCount = simplexIndex;
            return distanceOutput;
        }

        // Assure distance progression
        const oldDistanceSq = distanceSq;

        // Compute closest point
        const closestPoint: Vec3 = switch (simplex.count) {
            1 => vs[0].w,
            2 => c.b3Blend2(vs[0].a, vs[0].w, vs[1].a, vs[1].w),
            3 => c.b3Blend3(vs[0].a, vs[0].w, vs[1].a, vs[1].w, vs[2].a, vs[2].w),
            4 => c.b3Add(c.b3Blend2(vs[0].a, vs[0].w, vs[1].a, vs[1].w), c.b3Blend2(vs[2].a, vs[2].w, vs[3].a, vs[3].w)),
            else => blk: {
                base.assert(false); // Should never get here!
                break :blk c.b3Vec3_zero;
            },
        };

        distanceSq = c.b3Dot(closestPoint, closestPoint);

        if (distanceSq >= oldDistanceSq) {
            // No progress - reconstruct last simplex
            base.assert(backup.count != 0);
            simplex = backup;
            break;
        }

        // Build new tentative support point
        const searchDirection: Vec3 = switch (simplex.count) {
            // v = -A
            1 => c.b3Neg(vs[0].w),
            2 => blk: {
                // v = (AB x AO) x AB
                const a = vs[0].w;
                const b = vs[1].w;

                const ab = c.b3Sub(b, a);

                break :blk c.b3Cross(c.b3Cross(ab, c.b3Neg(a)), ab);
            },
            3 => blk: {
                // v = AB x AC or v = AC x AB
                const a = vs[0].w;
                const b = vs[1].w;
                const cc = vs[2].w;

                const ab = c.b3Sub(b, a);
                const ac = c.b3Sub(cc, a);

                const n = c.b3Cross(ab, ac);

                break :blk if (c.b3Dot(n, a) < 0.0) n else c.b3Neg(n);
            },
            else => blk: {
                base.assert(false); // Should never get here!
                break :blk c.b3Vec3_zero;
            },
        };

        if (c.b3LengthSquared(searchDirection) < 1000.0 * std.math.floatMin(f32)) {
            // The origin is probably contained by a line segment or triangle.
            // Thus the shapes are overlapped.
            const witness = computeWitnessPoints(&simplex);
            distanceOutput.pointA = witness.a;
            distanceOutput.pointB = witness.b;
            distanceOutput.normal = c.b3Vec3_zero;
            distanceOutput.distance = 0.0;
            distanceOutput.iterations = iteration;
            distanceOutput.simplexCount = simplexIndex;
            return distanceOutput;
        }

        normal = c.b3Neg(searchDirection);

        // Get new support points
        const searchDirection1 = searchDirection;
        const indexA = b3GetProxySupport(&input.proxyA, c.b3Neg(searchDirection1));
        const supportA = proxyPoint(&input.proxyA, indexA);
        const searchDirection2 = c.b3MulMV(mt, searchDirection);
        const indexB = b3GetProxySupport(&input.proxyB, searchDirection2);
        const supportB = c.b3Add(c.b3MulMV(m, proxyPoint(&input.proxyB, indexB)), xf.p);

        // Save current simplex and add new vertex - this can fail if we detect cycling
        backup = simplex;

        // Check for duplicate support points. This is the main termination criteria.
        const duplicate = for (vs[0..@intCast(simplex.count)]) |vertex| {
            if (vertex.indexA == indexA and vertex.indexB == indexB) break true;
        } else false;

        if (duplicate) break;

        // Field by field: the C leaves the new vertex's weight `a` as it was.
        const vertex = &vs[@intCast(simplex.count)];
        vertex.indexA = indexA;
        vertex.indexB = indexB;
        vertex.wA = supportA;
        vertex.wB = supportB;
        vertex.w = c.b3Sub(supportB, supportA);
        simplex.count += 1;
    }

    // Build witness points.
    const witness = computeWitnessPoints(&simplex);

    distanceOutput.pointA = witness.a;
    distanceOutput.pointB = witness.b;
    distanceOutput.iterations = iteration;
    distanceOutput.simplexCount = simplexIndex;

    normal = c.b3Normalize(normal);
    if (c.b3IsNormalized(normal) == false) {
        // Treat as overlap
        distanceOutput.distance = 0.0;
        distanceOutput.normal = c.b3Vec3_zero;
        return distanceOutput;
    }

    // Results stay in frame A
    distanceOutput.distance = c.b3Distance(witness.a, witness.b);
    distanceOutput.normal = normal;

    // Apply radii if requested
    if (input.useRadii) {
        const rA = input.proxyA.radius;
        const rB = input.proxyB.radius;
        distanceOutput.distance = c.b3MaxFloat(0.0, distanceOutput.distance - rA - rB);

        // Keep closest points on perimeter even if overlapped, this way the points move smoothly.
        distanceOutput.pointA = c.b3Add(distanceOutput.pointA, c.b3MulSV(rA, normal));
        distanceOutput.pointB = c.b3Sub(distanceOutput.pointB, c.b3MulSV(rB, normal));
    }

    // Simplex is useful, cache it.
    writeCache(cache, &simplex);

    return distanceOutput;
}

fn logProxyPoints(comptime format: [*:0]const u8, proxy: *const ShapeProxy) void {
    for (0..@intCast(proxy.count)) |i| {
        const p = proxy.points[i];
        c.b3Log(format, @as(c_int, @intCast(i)), @as(f64, p.x), @as(f64, p.y), @as(f64, p.z));
    }
}

// Separation function:
// f(t) = (c2 + t * dp2 - c1 - t * dp1 ) * n

// Root finding : f(t) - target = 0
// (c2 + t * dp2 - c1 - t * dp1 ) * n - target = 0
// (c2 - c1) * n + t * (dp2 - dp1) * n - target = 0
// t = [target - (c2 - c1) * n] / [(dp2 - dp1) * n]
// t = (target - d) / [(dp2 - dp1) * n]

pub export fn b3ShapeCast(input: *const c.b3ShapeCastPairInput) c.b3CastOutput {
    // Compute tolerance
    const slop = linearSlop();
    const totalRadius = input.proxyA.radius + input.proxyB.radius;
    var target = c.b3MaxFloat(slop, totalRadius - slop);
    const tolerance = 0.25 * slop;

    base.assert(target > tolerance);

    // Prepare input for distance query
    var cache: SimplexCache = .{};

    var alpha: f32 = 0.0;

    var distanceInput: c.b3DistanceInput = .{
        .proxyA = input.proxyA,
        .proxyB = input.proxyB,
        .useRadii = false,
        // The whole cast runs in frame A. Advance the relative pose of B in float each iteration,
        // which keeps the math near the local origin and avoids re-relativizing world poses.
        .transform = input.transform,
    };

    const delta2 = input.translationB;
    var output: c.b3CastOutput = .{ .triangleIndex = c.B3_NULL_INDEX };

    var iteration: c_int = 0;
    const maxIterations = 20;

    while (iteration < maxIterations) : (iteration += 1) {
        output.iterations += 1;

        const distanceOutput = b3ShapeDistance(&distanceInput, &cache, null, 0);

        if (distanceOutput.distance < target + tolerance) {
            if (iteration == 0) {
                if (input.canEncroach and distanceOutput.distance > 2.0 * slop) {
                    target = distanceOutput.distance - slop;
                } else if (input.canEncroach and distanceOutput.distance > 0.0) {
                    // This is for box movers and can't normally be reached by capsule
                    // movers or regular shape casts.

                    // Near-target start without overlap: advance by first order while
                    // retaining a rest separation. Sweeps that cannot consume the free
                    // gap (receding, tangential, grazing) miss.
                    const retained = 0.5 * slop;
                    const needed = distanceOutput.distance - retained;
                    const approach = -c.b3Dot(delta2, distanceOutput.normal);
                    if (approach <= c.b3MaxFloat(needed, 0.0)) {
                        // Moving away, no hit.
                        return output;
                    }

                    const fraction = if (needed > 0.0) needed / approach else 0.0;
                    if (fraction >= input.maxFraction) {
                        // Still no hit because the max fraction is small.
                        return output;
                    }

                    output.fraction = fraction;
                    output.point = c.b3MulAdd(distanceOutput.pointA, input.proxyA.radius, distanceOutput.normal);
                    output.normal = distanceOutput.normal;
                    output.hit = true;
                    return output;
                } else {
                    // Initial overlap
                    output.hit = true;

                    // Compute a common point
                    const c1 = c.b3MulAdd(distanceOutput.pointA, input.proxyA.radius, distanceOutput.normal);
                    const c2 = c.b3MulAdd(distanceOutput.pointB, -input.proxyB.radius, distanceOutput.normal);
                    output.point = c.b3Lerp(c1, c2, 0.5);
                    return output;
                }
            } else {
                // Logging for bad input data
                if (distanceOutput.distance > 0.0 and c.b3IsNormalized(distanceOutput.normal) == false) {
                    logProxyPoints("pointA[%d] = {%.9f, %.9f, %.9f}", &input.proxyA);
                    c.b3Log("radiusA = %.9f", @as(f64, input.proxyA.radius));

                    logProxyPoints("pointB[%d] = {%.9f, %.9f, %.9f}", &input.proxyB);
                    c.b3Log("radiusB = %.9f", @as(f64, input.proxyB.radius));

                    const xf = input.transform;
                    c.b3Log("transform = {{%.9f, %.9f, %.9f}, {{%.9f, %.9f, %.9f}, %.9f}", @as(f64, xf.p.x), @as(f64, xf.p.y), @as(f64, xf.p.z), @as(f64, xf.q.v.x), @as(f64, xf.q.v.y), @as(f64, xf.q.v.z), @as(f64, xf.q.s));

                    const t = input.translationB;
                    c.b3Log("t = {%.9f, %.9f, %.9f}", @as(f64, t.x), @as(f64, t.y), @as(f64, t.z));

                    c.b3Log("maxFraction = %.9f, canEncroach = %d", @as(f64, input.maxFraction), @as(c_int, @intFromBool(input.canEncroach)));

                    // Numerical problem. Likely extreme input.
                    return output;
                }

                // Hitting this assert implies that the algorithm brought the shapes too close.
                // B3_ASSERT( distanceOutput.distance > 0.0f && b3IsNormalized( distanceOutput.normal ) );

                output.fraction = alpha;
                output.point = c.b3MulAdd(distanceOutput.pointA, input.proxyA.radius, distanceOutput.normal);
                output.normal = distanceOutput.normal;
                output.hit = true;
                return output;
            }
        }

        base.assert(distanceOutput.distance > 0.0);
        base.assert(c.b3IsNormalized(distanceOutput.normal));

        // Check if shapes are approaching each other
        const denominator = c.b3Dot(delta2, distanceOutput.normal);
        if (denominator >= 0.0) {
            // Miss
            return output;
        }

        // Advance sweep
        alpha += (target - distanceOutput.distance) / denominator;
        if (alpha >= input.maxFraction) {
            // Success!
            return output;
        }

        distanceInput.transform.p = c.b3MulAdd(input.transform.p, alpha, delta2);
    }

    // Failure!
    return output;
}

pub export fn b3GetSweepTransform(sweep: *const Sweep, time: f32) Transform {
    const q = c.b3NLerp(sweep.q1, sweep.q2, time);
    return .{ .q = q, .p = c.b3Sub(c.b3Lerp(sweep.c1, sweep.c2, time), c.b3RotateVector(q, sweep.localCenter)) };
}

fn getFinalSweepTransform(sweep: *const Sweep) Transform {
    const q = sweep.q2;
    return .{ .q = q, .p = c.b3Sub(sweep.c2, c.b3RotateVector(q, sweep.localCenter)) };
}

fn uniqueCount(vertexCount: c_int, vertices: [3]c_int) c_int {
    base.assert(1 <= vertexCount and vertexCount <= 3);

    switch (vertexCount) {
        1 => return 1,
        2 => return if (vertices[0] != vertices[1]) 2 else 1,
        3 => {
            if (vertices[0] != vertices[1] and vertices[0] != vertices[2] and vertices[1] != vertices[2]) {
                // All different
                return 3;
            }

            if (vertices[0] == vertices[1] and vertices[0] == vertices[2] and vertices[1] == vertices[2]) {
                // All equal
                return 1;
            }

            return 2;
        },
        else => {
            base.assert(false); // Should never get here!
            return 0;
        },
    }
}

// This checks if the cross product of two edges switches direction.
fn checkFastEdges(xfA: Transform, localEdgeA: Vec3, xfB: Transform, localEdgeB: Vec3, axis0: Vec3) bool {
    // By taking the local witness axes we make sure that we
    // get the correct orientations (e.g. if one axis was flipped)!
    const edgeA = c.b3RotateVector(xfA.q, localEdgeA);
    const edgeB = c.b3RotateVector(xfB.q, localEdgeB);
    const axis = c.b3Cross(edgeA, edgeB);
    return c.b3Dot(axis, axis0) < 0.0;
}

const SeparationType = enum { unknown, vertices, edges, faceA, faceB };

const SeparationFunction = struct {
    proxyA: *const ShapeProxy,
    proxyB: *const ShapeProxy,
    sweepA: Sweep,
    sweepB: Sweep,

    // These are associated with different bodies depending on the separation function type.
    // It could be two local vectors/points on the same body (for example, both on bodyA).
    witness1: Vec3 = c.b3Vec3_zero,
    witness2: Vec3 = c.b3Vec3_zero,

    kind: SeparationType = .unknown,
};

/// The edge/edge witness, shared by the two- and three-vertex caches (they
/// differ only in the parallel tolerance). localEdgeA and localEdgeB are unit.
fn setEdgeWitness(fcn: *SeparationFunction, qA: Quat, qB: Quat, deltaP: Vec3, worldNormal: Vec3, vA1: Vec3, localEdgeA: Vec3, vB1: Vec3, localEdgeB_in: Vec3, kToleranceSquared: f32) void {
    var localEdgeB = localEdgeB_in;
    const edgeA = c.b3RotateVector(qA, localEdgeA);
    const edgeB = c.b3RotateVector(qB, localEdgeB);

    var axis = c.b3Cross(edgeA, edgeB);
    const lengthSquared = c.b3LengthSquared(axis);

    // Skip near parallel edges: |e1 x e1| = sin(alpha) * |e1| * |e2|
    if (lengthSquared < kToleranceSquared) {
        // The axis is not safe to normalize so we use a world axis instead!
        fcn.kind = .vertices;
        fcn.witness1 = worldNormal;
        return;
    }

    const delta = c.b3Add(c.b3Sub(c.b3RotateVector(qB, vB1), c.b3RotateVector(qA, vA1)), deltaP);
    if (c.b3Dot(delta, axis) < 0.0) {
        // Make axis point from A to B
        axis = c.b3Neg(axis);
        localEdgeB = c.b3Neg(localEdgeB);
    }

    // Check for possible sign flip in edge/edge cross product
    const xfA2 = getFinalSweepTransform(&fcn.sweepA);
    const xfB2 = getFinalSweepTransform(&fcn.sweepB);
    const fastEdges = checkFastEdges(xfA2, localEdgeA, xfB2, localEdgeB, axis);
    if (fastEdges) {
        // Not safe to use local edges, fall back to initial world space axis instead
        fcn.kind = .vertices;
        fcn.witness1 = c.b3Normalize(axis);
    } else {
        // Edge cross product is safe. This converges faster than a fixed axis.
        fcn.kind = .edges;
        fcn.witness1 = localEdgeA;
        fcn.witness2 = localEdgeB;
    }
}

fn makeSeparationFunction(cache: SimplexCache, proxyA: *const ShapeProxy, sweepA: *const Sweep, proxyB: *const ShapeProxy, sweepB: *const Sweep, worldNormal: Vec3, t1: f32) SeparationFunction {
    base.assert(1 <= cache.count and cache.count <= 3);

    var fcn: SeparationFunction = .{ .proxyA = proxyA, .proxyB = proxyB, .sweepA = sweepA.*, .sweepB = sweepB.*, .kind = .unknown };

    var indexA = [3]c_int{ cache.indexA[0], cache.indexA[1], cache.indexA[2] };
    var indexB = [3]c_int{ cache.indexB[0], cache.indexB[1], cache.indexB[2] };

    const uniqueCountA = uniqueCount(cache.count, indexA);
    const uniqueCountB = uniqueCount(cache.count, indexB);

    const xfA1 = b3GetSweepTransform(sweepA, t1);
    const xfB1 = b3GetSweepTransform(sweepB, t1);

    const qA = xfA1.q;
    const qB = xfB1.q;

    // Minimize round-off
    const deltaP = c.b3Sub(xfB1.p, xfA1.p);

    switch (cache.count) {
        1 => {
            // Witness is the world space direction
            fcn.kind = .vertices;
            fcn.witness1 = worldNormal;
        },
        2 => {
            if (uniqueCountA == 2 and uniqueCountB == 2) {
                // Edge/Edge
                const vA1 = proxyPoint(proxyA, indexA[0]);
                const localEdgeA = c.b3Normalize(c.b3Sub(proxyPoint(proxyA, indexA[1]), vA1));

                const vB1 = proxyPoint(proxyB, indexB[0]);
                const localEdgeB = c.b3Normalize(c.b3Sub(proxyPoint(proxyB, indexB[1]), vB1));

                setEdgeWitness(&fcn, qA, qB, deltaP, worldNormal, vA1, localEdgeA, vB1, localEdgeB, @as(f32, 0.05) * @as(f32, 0.05));
            } else {
                // Vertex versus edge, use world axis witness
                fcn.kind = .vertices;
                fcn.witness1 = worldNormal;
            }
        },
        3 => {
            if (uniqueCountA == 3) {
                const vA1 = proxyPoint(proxyA, indexA[0]);
                const vA2 = proxyPoint(proxyA, indexA[1]);
                const vA3 = proxyPoint(proxyA, indexA[2]);
                var localAxisA = c.b3Cross(c.b3Sub(vA2, vA1), c.b3Sub(vA3, vA1));
                localAxisA = c.b3Normalize(localAxisA);
                const axisA = c.b3RotateVector(qA, localAxisA);

                const localPointA = c.b3MulSV(@as(f32, 1.0) / 3.0, c.b3Add(c.b3Add(vA1, vA2), vA3));
                const localPointB = proxyPoint(proxyB, indexB[0]);
                const delta = c.b3Add(c.b3Sub(c.b3RotateVector(qB, localPointB), c.b3RotateVector(qA, localPointA)), deltaP);

                if (c.b3Dot(delta, axisA) < 0.0) {
                    // Make axis point from A to B
                    localAxisA = c.b3Neg(localAxisA);
                }

                // Witness is the local plane of faceA
                fcn.kind = .faceA;
                fcn.witness1 = localAxisA;
                fcn.witness2 = localPointA;
            } else if (uniqueCountB == 3) {
                const vB1 = proxyPoint(proxyB, indexB[0]);
                const vB2 = proxyPoint(proxyB, indexB[1]);
                const vB3 = proxyPoint(proxyB, indexB[2]);
                var localAxisB = c.b3Cross(c.b3Sub(vB2, vB1), c.b3Sub(vB3, vB1));
                localAxisB = c.b3Normalize(localAxisB);
                const axisB = c.b3RotateVector(qB, localAxisB);

                const localPointA = proxyPoint(proxyA, indexA[0]);
                const localPointB = c.b3MulSV(@as(f32, 1.0) / 3.0, c.b3Add(c.b3Add(vB1, vB2), vB3));
                const delta = c.b3Sub(c.b3Sub(c.b3RotateVector(qA, localPointA), c.b3RotateVector(qB, localPointB)), deltaP);

                if (c.b3Dot(delta, axisB) < 0.0) {
                    // Make axis point from B to A
                    localAxisB = c.b3Neg(localAxisB);
                }

                // Witness is the local plane of faceB
                fcn.kind = .faceB;
                fcn.witness1 = localAxisB;
                fcn.witness2 = localPointB;
            } else {
                base.assert(uniqueCountA == 2 and uniqueCountB == 2);

                if (indexA[0] == indexA[1]) {
                    // Make first two indices are unique
                    indexA[1] = indexA[2];
                    base.assert(indexA[0] != indexA[1]);
                }

                const vA1 = proxyPoint(proxyA, indexA[0]);
                const vA2 = proxyPoint(proxyA, indexA[1]);
                const localEdgeA = c.b3Normalize(c.b3Sub(vA2, vA1));

                if (indexB[0] == indexB[1]) {
                    // Make first two indices are unique
                    indexB[1] = indexB[2];
                    base.assert(indexB[0] != indexB[1]);
                }

                const vB1 = proxyPoint(proxyB, indexB[0]);
                const vB2 = proxyPoint(proxyB, indexB[1]);
                const localEdgeB = c.b3Normalize(c.b3Sub(vB2, vB1));

                setEdgeWitness(&fcn, qA, qB, deltaP, worldNormal, vA1, localEdgeA, vB1, localEdgeB, @as(f32, 0.005) * @as(f32, 0.005));
            }
        },
        else => base.assert(false), // Should never get here!
    }

    return fcn;
}

fn findMinSeparation(fcn: *const SeparationFunction, indexA: *c_int, indexB: *c_int, t: f32) f32 {
    const xfA = b3GetSweepTransform(&fcn.sweepA, t);
    const xfB = b3GetSweepTransform(&fcn.sweepB, t);
    const proxyA = fcn.proxyA;
    const proxyB = fcn.proxyB;

    switch (fcn.kind) {
        .vertices => {
            const axis = fcn.witness1;

            const localAxisA = c.b3InvRotateVector(xfA.q, axis);
            const localAxisB = c.b3InvRotateVector(xfB.q, c.b3Neg(axis));

            indexA.* = b3GetPointSupport(proxyA.points, proxyA.count, localAxisA);
            indexB.* = b3GetPointSupport(proxyB.points, proxyB.count, localAxisB);

            const deltaP = c.b3Sub(xfB.p, xfA.p);
            const localPointA = proxyPoint(proxyA, indexA.*);
            const localPointB = proxyPoint(proxyB, indexB.*);
            const delta = c.b3Add(c.b3Sub(c.b3RotateVector(xfB.q, localPointB), c.b3RotateVector(xfA.q, localPointA)), deltaP);
            return c.b3Dot(delta, axis);
        },
        .edges => {
            const edgeA = c.b3RotateVector(xfA.q, fcn.witness1);
            const edgeB = c.b3RotateVector(xfB.q, fcn.witness2);
            var axis = c.b3Cross(edgeA, edgeB);
            base.assert(axis.x != 0.0 or axis.y != 0.0 or axis.z != 0.0);
            axis = c.b3Normalize(axis);

            const axisA = c.b3InvRotateVector(xfA.q, axis);
            indexA.* = b3GetPointSupport(proxyA.points, proxyA.count, axisA);

            const axisB = c.b3InvRotateVector(xfB.q, axis);
            indexB.* = b3GetPointSupport(proxyB.points, proxyB.count, c.b3Neg(axisB));

            const deltaP = c.b3Sub(xfB.p, xfA.p);
            const localPointA = proxyPoint(proxyA, indexA.*);
            const localPointB = proxyPoint(proxyB, indexB.*);
            const delta = c.b3Add(c.b3Sub(c.b3RotateVector(xfB.q, localPointB), c.b3RotateVector(xfA.q, localPointA)), deltaP);

            return c.b3Dot(delta, axis);
        },
        .faceA => {
            const normal = c.b3RotateVector(xfA.q, fcn.witness1);
            indexA.* = -1;
            const pointA = c.b3TransformPoint(xfA, fcn.witness2);

            const axisB = c.b3InvRotateVector(xfB.q, normal);
            indexB.* = b3GetPointSupport(proxyB.points, proxyB.count, c.b3Neg(axisB));
            const pointB = c.b3TransformPoint(xfB, proxyPoint(proxyB, indexB.*));

            return c.b3Dot(c.b3Sub(pointB, pointA), normal);
        },
        .faceB => {
            const normal = c.b3RotateVector(xfB.q, fcn.witness1);

            const axisA = c.b3InvRotateVector(xfA.q, normal);
            indexA.* = b3GetPointSupport(proxyA.points, proxyA.count, c.b3Neg(axisA));
            const pointA = c.b3TransformPoint(xfA, proxyPoint(proxyA, indexA.*));

            indexB.* = -1;
            const pointB = c.b3TransformPoint(xfB, fcn.witness2);

            return c.b3Dot(c.b3Sub(pointA, pointB), normal);
        },
        .unknown => {
            base.assert(false); // Should never get here!
            return 0.0;
        },
    }
}

fn evaluateSeparation(fcn: *const SeparationFunction, index1: c_int, index2: c_int, beta: f32) f32 {
    const transform1 = b3GetSweepTransform(&fcn.sweepA, beta);
    const transform2 = b3GetSweepTransform(&fcn.sweepB, beta);

    switch (fcn.kind) {
        .vertices => {
            const axis = fcn.witness1;

            const point1 = c.b3TransformPoint(transform1, proxyPoint(fcn.proxyA, index1));
            const point2 = c.b3TransformPoint(transform2, proxyPoint(fcn.proxyB, index2));

            return c.b3Dot(c.b3Sub(point2, point1), axis);
        },
        .edges => {
            const edge1 = c.b3RotateVector(transform1.q, fcn.witness1);
            const edge2 = c.b3RotateVector(transform2.q, fcn.witness2);
            const axis = c.b3Normalize(c.b3Cross(edge1, edge2));

            const point1 = c.b3TransformPoint(transform1, proxyPoint(fcn.proxyA, index1));
            const point2 = c.b3TransformPoint(transform2, proxyPoint(fcn.proxyB, index2));

            return c.b3Dot(c.b3Sub(point2, point1), axis);
        },
        .faceA => {
            const axis = c.b3RotateVector(transform1.q, fcn.witness1);

            const point1 = c.b3TransformPoint(transform1, fcn.witness2);
            const point2 = c.b3TransformPoint(transform2, proxyPoint(fcn.proxyB, index2));

            return c.b3Dot(c.b3Sub(point2, point1), axis);
        },
        .faceB => {
            const axis = c.b3RotateVector(transform2.q, fcn.witness1);

            const point1 = c.b3TransformPoint(transform1, proxyPoint(fcn.proxyA, index1));
            const point2 = c.b3TransformPoint(transform2, fcn.witness2);

            return c.b3Dot(c.b3Sub(point1, point2), axis);
        },
        .unknown => {
            base.assert(false); // Should never get here!
            return 0.0;
        },
    }
}

fn forceFixedAxis(fcn: *SeparationFunction, beta: f32) void {
    base.assert(fcn.kind == .edges);

    const transform1 = b3GetSweepTransform(&fcn.sweepA, beta);
    const transform2 = b3GetSweepTransform(&fcn.sweepB, beta);

    const edge1 = c.b3RotateVector(transform1.q, fcn.witness1);
    const edge2 = c.b3RotateVector(transform2.q, fcn.witness2);
    const axis = c.b3Normalize(c.b3Cross(edge1, edge2));

    fcn.kind = .vertices;
    fcn.witness1 = axis;
    fcn.witness2 = c.b3Vec3_zero;
}

/// Averaged hit point, shifted back from the origin.
fn averagedHitPoint(worldPointA: Vec3, radiusA: f32, worldPointB: Vec3, radiusB: f32, worldNormal: Vec3, origin: Vec3) Vec3 {
    const pA = c.b3MulAdd(worldPointA, radiusA, worldNormal);
    const pB = c.b3MulAdd(worldPointB, -radiusB, worldNormal);
    return c.b3Add(c.b3Lerp(pA, pB, 0.5), origin);
}

// Time of Impact using root finding
pub export fn b3TimeOfImpact(input: *const c.b3TOIInput) c.b3TOIOutput {
    // Set these to invalid values so they can be validated on exit
    var output: c.b3TOIOutput = .{ .state = c.b3_toiStateUnknown, .fraction = -1.0 };

    var sweepA = input.sweepA;
    var sweepB = input.sweepB;

    // Shift to origin
    const origin = sweepA.c1;
    sweepA.c1 = c.b3Vec3_zero;
    sweepA.c2 = c.b3Sub(sweepA.c2, origin);
    sweepB.c1 = c.b3Sub(sweepB.c1, origin);
    sweepB.c2 = c.b3Sub(sweepB.c2, origin);

    const proxyA = input.proxyA;
    const proxyB = input.proxyB;

    const maxPushBackIterations = proxyA.count + proxyB.count;
    const tMax = input.maxFraction;

    // Setup target distance and tolerance
    const slop = linearSlop();
    const totalRadius = proxyA.radius + proxyB.radius;

    // Bring it to just touch then the contact will be made rigid in the solver.
    const target = c.b3MaxFloat(slop, totalRadius);
    const tolerance = 0.25 * slop;
    base.assert(target > tolerance);

    var t1: f32 = 0.0;
    const maxIterations = 25;
    var distanceIterations: c_int = 0;

    // Prepare input for distance query.
    var cache: SimplexCache = .{};
    var distanceInput: c.b3DistanceInput = .{ .proxyA = proxyA, .proxyB = proxyB, .useRadii = false };

    // The outer loop progressively attempts to compute new separating axes.
    // This loop terminates when an axis is repeated (no progress is made).
    while (true) {
        // Get the distance between shapes. We can also use the results to get a separating axis.
        const xfA = b3GetSweepTransform(&sweepA, t1);
        const xfB = b3GetSweepTransform(&sweepB, t1);
        distanceInput.transform = c.b3InvMulTransforms(xfA, xfB);
        const distanceOutput = b3ShapeDistance(&distanceInput, &cache, null, 0);
        output.distance = distanceOutput.distance;

        // The distance query runs in frame A, project the witness data back to the shifted world
        const worldNormal = c.b3RotateVector(xfA.q, distanceOutput.normal);
        const worldPointA = c.b3TransformPoint(xfA, distanceOutput.pointA);
        const worldPointB = c.b3TransformPoint(xfA, distanceOutput.pointB);

        output.distanceIterations += 1;
        distanceIterations += 1;

        // If the shapes are overlapped, we give up on continuous collision.
        if (distanceOutput.distance <= 0.0) {
            output.state = c.b3_toiStateOverlapped;
            output.fraction = 0.0;
            output.point = averagedHitPoint(worldPointA, proxyA.radius, worldPointB, proxyB.radius, worldNormal, origin);
            output.normal = worldNormal;
            break;
        }

        if (distanceOutput.distance <= target + tolerance) {
            // Success!
            output.state = c.b3_toiStateHit;
            output.point = averagedHitPoint(worldPointA, proxyA.radius, worldPointB, proxyB.radius, worldNormal, origin);
            output.normal = worldNormal;
            output.fraction = t1;
            break;
        }

        if (distanceIterations == maxIterations) {
            // Progress too slow. This can happen when a capsule rotates around a
            // triangle vertex.
            output.state = c.b3_toiStateFailed;
            output.fraction = t1;
            output.point = averagedHitPoint(worldPointA, input.proxyA.radius, worldPointB, input.proxyB.radius, worldNormal, origin);
            output.normal = worldNormal;
            break;
        }

        // Initialize the separating axis.
        var function = makeSeparationFunction(cache, &proxyA, &sweepA, &proxyB, &sweepB, worldNormal, t1);

        // Compute the TOI on the separating axis. We do this by successively resolving the deepest point.
        var done = false;
        var t2 = tMax;
        var pushBackIterations: c_int = 0;
        while (true) {
            var indexA: c_int = undefined;
            var indexB: c_int = undefined;
            var s2 = findMinSeparation(&function, &indexA, &indexB, t2);

            // Is the final configuration separated?
            if (s2 - target > tolerance) {
                // Success!
                output.state = c.b3_toiStateSeparated;
                output.fraction = input.maxFraction;
                done = true;
                break;
            }

            // Has the separation reached tolerance?
            if (s2 >= target - tolerance) {
                // Advance the sweeps
                t1 = t2;
                break;
            }

            // Compute the initial separation of the witness points
            var s1 = evaluateSeparation(&function, indexA, indexB, t1);

            // Check for overlap. This might happen if the root finder runs out of iterations.
            if (s1 < target - tolerance) {
                // Failed!
                output.state = c.b3_toiStateFailed;
                output.fraction = t1;
                done = true;
                break;
            }

            // Has the separation reached tolerance?
            if (s1 <= target + tolerance) {
                // Success! t1 should hold the TOI (could be 0.0)
                output.state = c.b3_toiStateHit;
                output.fraction = t1;
                done = true;
                break;
            }

            // Compute 1D root of: f(x) - target = 0
            var rootIterationCount: c_int = 0;
            const maxRootIterations = 50;
            var a1 = t1;
            var a2 = t2;
            while (true) {
                // Use a mix of false position and bisection.
                const t = if ((rootIterationCount & 1) != 0)
                    // False position to improve convergence.
                    a1 + (target - s1) * (a2 - a1) / (s2 - s1)
                else
                    // Bisection to guarantee progress.
                    0.5 * (a1 + a2);

                output.rootIterations += 1;
                rootIterationCount += 1;

                const s = evaluateSeparation(&function, indexA, indexB, t);

                // Has the separation reached tolerance?
                if (c.b3AbsFloat(s - target) <= tolerance) {
                    // t2 holds a tentative value for t1
                    t2 = t;
                    break;
                }

                // Ensure we continue to bracket the root.
                if (s > target) {
                    a1 = t;
                    s1 = s;
                } else {
                    a2 = t;
                    s2 = s;
                }

                if (rootIterationCount == maxRootIterations) break;
            }

            // Restart the inner loop if we have a failing edge case.
            if (rootIterationCount == maxRootIterations - 1 and function.kind == .edges) {
                t2 = input.maxFraction;
                forceFixedAxis(&function, t1);
                base.assert(function.kind != .edges);
            }

            output.pushBackIterations += 1;
            pushBackIterations += 1;

            if (pushBackIterations == maxPushBackIterations) break;
        }

        if (done) {
            output.point = averagedHitPoint(worldPointA, input.proxyA.radius, worldPointB, input.proxyB.radius, worldNormal, origin);
            output.normal = worldNormal;
            break;
        }
    }

    // It is expected that the state and fraction are set before reaching this
    base.assert(output.state != c.b3_toiStateUnknown);
    base.assert(output.fraction >= 0.0);

    return output;
}
