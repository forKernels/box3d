//! Port of src/sensor.c.
//!
//! Sensor shapes need to
//! - detect begin and end overlap events
//! - events must be reported in deterministic order
//! - maintain an active list of overlaps for query
//!
//! Assumption
//! - sensors don't detect shapes on the same body
//!
//! Algorithm
//! Query all sensors for overlaps
//! Check against previous overlaps
//!
//! Data structures
//! Each sensor has an double buffered array of overlaps
//! These overlaps use a shape reference with index and generation
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

const SensorQueryContext = struct {
    world: *c.b3World,
    taskContext: *c.b3SensorTaskContext,
    sensor: *c.b3Sensor,
    sensorShape: *c.b3Shape,
    transform: c.b3Transform,
};

fn overlapSensor(sensorShape: *c.b3Shape, sensorTransform: c.b3Transform, visitorShape: *c.b3Shape, visitorTransform: c.b3Transform) bool {
    const proxy = c.b3MakeShapeProxy(visitorShape);

    // Get the visitor shape in the frame of the sensor
    const relativeTransform = c.b3InvMulTransforms(sensorTransform, visitorTransform);

    var localPoints: [c.B3_MAX_SHAPE_CAST_POINTS]c.b3Vec3 = undefined;
    var localProxy: c.b3ShapeProxy = undefined;

    localProxy.count = c.b3MinInt(proxy.count, c.B3_MAX_SHAPE_CAST_POINTS);
    for (localPoints[0..@intCast(localProxy.count)], 0..) |*point, i| {
        point.* = c.b3TransformPoint(relativeTransform, proxy.points[i]);
    }

    localProxy.points = &localPoints;
    localProxy.radius = proxy.radius;

    const shape = &sensorShape.unnamed_0;
    return switch (sensorShape.type) {
        c.b3_capsuleShape => c.b3OverlapCapsule(&shape.capsule, c.b3Transform_identity, &localProxy),
        c.b3_compoundShape => c.b3OverlapCompound(shape.compound, c.b3Transform_identity, &localProxy),
        c.b3_heightShape => c.b3OverlapHeightField(shape.heightField, c.b3Transform_identity, &localProxy),
        c.b3_hullShape => c.b3OverlapHull(shape.hull, c.b3Transform_identity, &localProxy),
        c.b3_meshShape => c.b3OverlapMesh(&shape.mesh, c.b3Transform_identity, &localProxy),
        c.b3_sphereShape => c.b3OverlapSphere(&shape.sphere, c.b3Transform_identity, &localProxy),
        else => blk: {
            base.assert(false);
            break :blk false;
        },
    };
}

fn sensorQueryCallback(proxyId: c_int, userData: u64, context: ?*anyopaque) callconv(.c) bool {
    _ = proxyId;

    // (int)userData
    const shapeId: c_int = @bitCast(@as(u32, @truncate(userData)));

    const queryContext: *SensorQueryContext = @ptrCast(@alignCast(context.?));
    const sensorShape = queryContext.sensorShape;
    const sensorShapeId = sensorShape.id;

    if (shapeId == sensorShapeId) {
        return true;
    }

    const world = queryContext.world;
    const otherShape = array.get(&world.shapes, shapeId);

    // Visitors must be convex.
    if (c.b3IsConvex(otherShape.type) == false) {
        return true;
    }

    // Are sensor events enabled on the other shape?
    if ((otherShape.flags & c.b3_enableSensorEvents) == 0) {
        return true;
    }

    // Skip shapes on the same body
    if (otherShape.bodyId == sensorShape.bodyId) {
        return true;
    }

    // Check filter
    if (c.b3ShouldShapesCollide(sensorShape.filter, otherShape.filter) == false) {
        return true;
    }

    // Custom user filter
    if ((sensorShape.flags & c.b3_enableCustomFiltering) != 0 or (otherShape.flags & c.b3_enableCustomFiltering) != 0) {
        if (queryContext.world.customFilterFcn) |customFilterFcn| {
            const idA: c.b3ShapeId = .{ .index1 = sensorShapeId + 1, .world0 = world.worldId, .generation = sensorShape.generation };
            const idB: c.b3ShapeId = .{ .index1 = shapeId + 1, .world0 = world.worldId, .generation = otherShape.generation };
            const shouldCollide = customFilterFcn(idA, idB, queryContext.world.customFilterContext);
            if (shouldCollide == false) {
                return true;
            }
        }
    }

    const otherTransform = c.b3ToRelativeTransform(c.b3GetBodyTransform(world, otherShape.bodyId), c.b3Pos_zero);

    const overlap = overlapSensor(sensorShape, queryContext.transform, otherShape, otherTransform);
    if (overlap == false) {
        return true;
    }

    // Record the overlap
    const sensor = queryContext.sensor;
    const shapeRef = array.emplace(&sensor.overlaps2);
    shapeRef.shapeId = shapeId;
    shapeRef.generation = otherShape.generation;

    return true;
}

fn bit(index: c_int) u32 {
    return @intCast(index);
}

/// qsort.h's QSORT: Sedgewick quicksort over indices with insertion sort below
/// Q_THRESH. The same comparisons and swaps in the same order as the macro, so
/// equal keys end where the C leaves them. `ctx` has less(i, j) and swap(i, j).
// shortcut: local to sensor.zig; broad_phase.c and hull.c also QSORT, lift it to a shared file when they port.
fn qsort(n: usize, ctx: anytype) void {
    if (n <= 1) return;

    const thresh = 16;
    var l: usize = 0;
    var r: usize = n - 1;
    var sp: usize = 0;
    var stack: [48]struct { l: usize, r: usize } = undefined;
    while (true) {
        if (r - l + 1 >= thresh) {
            // Q_PARTITION. The middle element, not to be confused with the median.
            const m = l + ((r - l) >> 1);
            // Reorder the second, the middle, and the last items.
            sort3(ctx, l + 1, m, r);
            // Place the median at the beginning.
            ctx.swap(l, m);
            // Partition [l+2, r-1] around the median in l; i and j start off by one.
            var i = l + 1;
            var j = r;
            while (true) {
                i += 1;
                while (ctx.less(i, l)) i += 1;
                j -= 1;
                while (ctx.less(l, j)) j -= 1;
                if (i >= j) break;
                ctx.swap(i, j);
            }
            // Compensate for the i==j case.
            i = j + 1;
            // Put the median to its final place.
            ctx.swap(l, j);
            // The median is not part of the left subfile.
            j -= 1;

            // Q_SUBFILES: the larger subfile first.
            const big_l, const big_r, const small_l, const small_r = if (j - l >= r - i) .{ l, j, i, r } else .{ i, r, l, j };
            if (small_l == small_r) {
                l = big_l;
                r = big_r;
            } else {
                stack[sp] = .{ .l = big_l, .r = big_r };
                sp += 1;
                l = small_l;
                r = small_r;
            }
        } else {
            // Q_INSERTION_SORT
            var i = l + 1;
            while (i <= r) : (i += 1) {
                var j = i;
                while (j > l and ctx.less(j, j - 1)) : (j -= 1) ctx.swap(j, j - 1);
            }
            // Pop subfiles from the stack, until it gets empty.
            if (sp == 0) break;
            sp -= 1;
            l = stack[sp].l;
            r = stack[sp].r;
        }
    }
}

/// Q_SORT3
fn sort3(ctx: anytype, a1: usize, a2: usize, a3: usize) void {
    if (ctx.less(a2, a1)) {
        if (ctx.less(a3, a2)) {
            ctx.swap(a1, a3);
        } else {
            ctx.swap(a1, a2);
            if (ctx.less(a3, a2)) ctx.swap(a2, a3);
        }
    } else if (ctx.less(a3, a2)) {
        ctx.swap(a2, a3);
        if (ctx.less(a2, a1)) ctx.swap(a1, a2);
    }
}

/// LESS / SWAP for sorting visitors by shape id.
const VisitorOrder = struct {
    visitors: []c.b3Visitor,

    fn less(self: VisitorOrder, i: usize, j: usize) bool {
        return self.visitors[i].shapeId < self.visitors[j].shapeId;
    }

    fn swap(self: VisitorOrder, i: usize, j: usize) void {
        std.mem.swap(c.b3Visitor, &self.visitors[i], &self.visitors[j]);
    }
};

fn items(a: anytype) []std.meta.Child(@FieldType(@TypeOf(a.*), "data")) {
    return if (a.count > 0) a.data[0..@intCast(a.count)] else &.{};
}

fn sensorTask(startIndex: c_int, endIndex: c_int, workerIndex: c_int, context: ?*anyopaque) callconv(.c) void {
    const world: *c.b3World = @ptrCast(@alignCast(context.?));
    base.assert(workerIndex < world.workerCount);
    const taskContext = array.get(&world.sensorTaskContexts, workerIndex);

    base.assert(startIndex < endIndex);

    const trees = &world.broadPhase.trees;
    var sensorIndex = startIndex;
    while (sensorIndex < endIndex) : (sensorIndex += 1) {
        const sensor = array.get(&world.sensors, sensorIndex);
        const sensorShape = array.get(&world.shapes, sensor.shapeId);

        // Swap overlap arrays
        std.mem.swap(c.b3DynamicArray_b3Visitor, &sensor.overlaps1, &sensor.overlaps2);
        array.clear(&sensor.overlaps2);

        // Append sensor hits
        array.append(&sensor.overlaps2, sensor.hits.data, sensor.hits.count);

        // Clear the hits
        array.clear(&sensor.hits);

        const body = array.get(&world.bodies, sensorShape.bodyId);
        if (body.setIndex == c.b3_disabledSet or (sensorShape.flags & c.b3_enableSensorEvents) == 0) {
            if (sensor.overlaps1.count != 0) {
                // This sensor is dropping all overlaps because it has been disabled.
                c.b3SetBit(&taskContext.eventBits, bit(sensorIndex));
            }
            continue;
        }

        const transform = c.b3ToRelativeTransform(c.b3GetBodyTransformQuick(world, body), c.b3Pos_zero);

        var queryContext: SensorQueryContext = .{
            .world = world,
            .taskContext = taskContext,
            .sensor = sensor,
            .sensorShape = sensorShape,
            .transform = transform,
        };

        base.assert(sensorShape.sensorIndex == sensorIndex);
        const queryBounds = sensorShape.aabb;

        // Query all trees
        for (trees) |*tree| {
            _ = c.b3DynamicTree_Query(tree, queryBounds, sensorShape.filter.maskBits, false, sensorQueryCallback, &queryContext);
        }

        // Sort the overlaps to enable finding begin and end events.
        qsort(@intCast(sensor.overlaps2.count), VisitorOrder{ .visitors = items(&sensor.overlaps2) });

        // Remove duplicates from overlaps2 (sorted). Duplicates are possible due to the hit events appended earlier.
        var uniqueCount: usize = 0;
        const overlapData = items(&sensor.overlaps2);
        for (0..overlapData.len) |i| {
            if (uniqueCount == 0 or overlapData[i].shapeId != overlapData[uniqueCount - 1].shapeId) {
                overlapData[uniqueCount] = overlapData[i];
                uniqueCount += 1;
            }
        }
        sensor.overlaps2.count = @intCast(uniqueCount);

        const count1 = sensor.overlaps1.count;
        const count2 = sensor.overlaps2.count;
        if (count1 != count2) {
            // something changed
            c.b3SetBit(&taskContext.eventBits, bit(sensorIndex));
        } else {
            for (items(&sensor.overlaps1), items(&sensor.overlaps2)) |s1, s2| {
                if (s1.shapeId != s2.shapeId or s1.generation != s2.generation) {
                    // something changed
                    c.b3SetBit(&taskContext.eventBits, bit(sensorIndex));
                    break;
                }
            }
        }
    }
}

pub export fn b3BeginSensors(world: *c.b3World) void {
    const sensorCount = world.sensors.count;
    if (sensorCount == 0) {
        return;
    }

    base.assert(world.workerCount > 0);

    var i: c_int = 0;
    while (i < world.workerCount) : (i += 1) {
        c.b3SetBitCountAndClear(&world.sensorTaskContexts.data[@intCast(i)].eventBits, @intCast(sensorCount));
    }

    // Parallel-for sensors overlaps
    const minRange = 16;
    c.b3StageParallelFor(world, c.b3_taskSensors, sensorTask, sensorCount, minRange, world);
}

fn visitorId(world: *const c.b3World, visitor: *const c.b3Visitor) c.b3ShapeId {
    return .{ .index1 = visitor.shapeId + 1, .world0 = world.worldId, .generation = visitor.generation };
}

pub export fn b3EndSensors(world: *c.b3World) void {
    const sensorCount = world.sensors.count;
    if (sensorCount == 0) {
        return;
    }

    const bitSet = &world.sensorTaskContexts.data[0].eventBits;
    var w: c_int = 1;
    while (w < world.workerCount) : (w += 1) {
        c.b3InPlaceUnion(bitSet, &world.sensorTaskContexts.data[@intCast(w)].eventBits);
    }

    // Iterate sensors bits and publish events
    // Process sensor state changes. Iterate over set bits
    const bits = bitSet.bits;
    const blockCount = bitSet.blockCount;

    var k: u32 = 0;
    while (k < blockCount) : (k += 1) {
        var word = bits[k];
        while (word != 0) {
            const ctz: u32 = @ctz(word);
            const sensorIndex: c_int = @intCast(64 * k + ctz);

            const sensor = array.get(&world.sensors, sensorIndex);
            const sensorShape = array.get(&world.shapes, sensor.shapeId);
            const sensorId: c.b3ShapeId = .{ .index1 = sensor.shapeId + 1, .world0 = world.worldId, .generation = sensorShape.generation };

            const endEvents = &world.sensorEndEvents[@intCast(world.endEventArrayIndex)];
            const refs1 = items(&sensor.overlaps1);
            const refs2 = items(&sensor.overlaps2);

            // overlaps1 can have overlaps that end
            // overlaps2 can have overlaps that begin
            var index1: usize = 0;
            var index2: usize = 0;
            while (index1 < refs1.len and index2 < refs2.len) {
                const r1 = &refs1[index1];
                const r2 = &refs2[index2];
                if (r1.shapeId == r2.shapeId) {
                    if (r1.generation < r2.generation) {
                        // end
                        array.push(endEvents, .{ .sensorShapeId = sensorId, .visitorShapeId = visitorId(world, r1) });
                        index1 += 1;
                    } else if (r1.generation > r2.generation) {
                        // begin
                        array.push(&world.sensorBeginEvents, .{ .sensorShapeId = sensorId, .visitorShapeId = visitorId(world, r2) });
                        index2 += 1;
                    } else {
                        // persisted
                        index1 += 1;
                        index2 += 1;
                    }
                } else if (r1.shapeId < r2.shapeId) {
                    // end
                    array.push(endEvents, .{ .sensorShapeId = sensorId, .visitorShapeId = visitorId(world, r1) });
                    index1 += 1;
                } else {
                    // begin
                    array.push(&world.sensorBeginEvents, .{ .sensorShapeId = sensorId, .visitorShapeId = visitorId(world, r2) });
                    index2 += 1;
                }
            }

            for (refs1[index1..]) |*r1| {
                // end
                array.push(endEvents, .{ .sensorShapeId = sensorId, .visitorShapeId = visitorId(world, r1) });
            }

            for (refs2[index2..]) |*r2| {
                // begin
                array.push(&world.sensorBeginEvents, .{ .sensorShapeId = sensorId, .visitorShapeId = visitorId(world, r2) });
            }

            // Clear the smallest set bit
            word = word & (word - 1);
        }
    }
}

pub export fn b3DestroySensor(world: *c.b3World, sensorShape: *c.b3Shape) void {
    const sensor = array.get(&world.sensors, sensorShape.sensorIndex);
    for (items(&sensor.overlaps2)) |*ref| {
        array.push(&world.sensorEndEvents[@intCast(world.endEventArrayIndex)], .{
            .sensorShapeId = .{
                .index1 = sensorShape.id + 1,
                .world0 = world.worldId,
                .generation = sensorShape.generation,
            },
            .visitorShapeId = visitorId(world, ref),
        });
    }

    // Destroy sensor
    array.destroy(&sensor.hits);
    array.destroy(&sensor.overlaps1);
    array.destroy(&sensor.overlaps2);

    const movedIndex = array.removeSwap(&world.sensors, sensorShape.sensorIndex);
    if (movedIndex != c.B3_NULL_INDEX) {
        // Fixup moved sensor
        const movedSensor = array.get(&world.sensors, sensorShape.sensorIndex);
        const otherSensorShape = array.get(&world.shapes, movedSensor.shapeId);
        otherSensorShape.sensorIndex = sensorShape.sensorIndex;
    }
}

test "qsort sorts with duplicate keys past Q_THRESH" {
    // More elements than Q_THRESH so partitioning and the subfile stack run.
    var prng = std.Random.DefaultPrng.init(7);
    var visitors: [200]c.b3Visitor = undefined;
    for (&visitors, 0..) |*v, i| v.* = .{ .shapeId = prng.random().intRangeLessThan(c_int, 0, 40), .generation = @intCast(i) };
    qsort(visitors.len, VisitorOrder{ .visitors = &visitors });
    for (visitors[1..], visitors[0 .. visitors.len - 1]) |b, a| try std.testing.expect(a.shapeId <= b.shapeId);
}
