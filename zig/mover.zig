//! Port of src/mover.c: the character mover's plane solver.
const base = @import("base.zig");
const c = base.c;
const Vec3 = c.b3Vec3;
const CollisionPlane = c.b3CollisionPlane;

/// B3_LINEAR_SLOP: a runtime call in C, so translate-c cannot make it a const.
fn linearSlop() f32 {
    return 0.005 * c.b3GetLengthUnitsPerMeter();
}

// planes is [*c]: public API, a caller may pass NULL with count 0.
pub export fn b3SolvePlanes(targetDelta: Vec3, planes: [*c]CollisionPlane, count: c_int) c.b3PlaneSolverResult {
    const n: usize = @intCast(count);
    for (0..n) |i| planes[i].push = 0.0;

    var delta = targetDelta;
    const tolerance = linearSlop();

    var iteration: c_int = 0;
    while (iteration < 20) : (iteration += 1) {
        var totalPush: f32 = 0.0;
        for (0..n) |planeIndex| {
            const plane = &planes[planeIndex];

            // Add slop to prevent jitter
            const separation = c.b3PlaneSeparation(plane.plane, delta) + linearSlop();

            var push = -separation;

            // Clamp accumulated push
            const accumulatedPush = plane.push;
            plane.push = c.b3ClampFloat(plane.push + push, 0.0, plane.pushLimit);
            push = plane.push - accumulatedPush;
            delta = c.b3MulAdd(delta, push, plane.plane.normal);

            // Track maximum push for convergence
            totalPush += c.b3AbsFloat(push);
        }

        if (totalPush < tolerance) break;
    }

    return .{ .delta = delta, .iterationCount = iteration };
}

pub export fn b3ClipVector(vector: Vec3, planes: [*c]const CollisionPlane, count: c_int) Vec3 {
    var v = vector;

    for (0..@intCast(count)) |planeIndex| {
        const plane = &planes[planeIndex];
        if (plane.push == 0.0 or plane.clipVelocity == false) continue;

        v = c.b3MulSub(v, c.b3MinFloat(0.0, c.b3Dot(v, plane.plane.normal)), plane.plane.normal);
    }

    return v;
}
