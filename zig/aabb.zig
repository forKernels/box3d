//! Port of src/aabb.c. The inline AABB helpers stay in aabb.h.
const std = @import("std");
const base = @import("base.zig");
const c = base.c;

const flt_epsilon = std.math.floatEps(f32); // FLT_EPSILON

/// Ray cast an AABB. This is a custom function used by height fields.
/// Similar to Real-time Collision Detection, p179.
/// todo try
/// https://www.scratchapixel.com/lessons/3d-basic-rendering/minimal-ray-tracer-rendering-simple-shapes/ray-box-intersection.html
pub export fn b3RayCastAABB(a: c.b3AABB, p1: c.b3Vec3, p2: c.b3Vec3, minFraction: *f32, maxFraction: *f32) bool {
    // Ray direction and length
    const d = c.b3Sub(p2, p1);
    const rayLength = c.b3Length(d);

    // Handle degenerate ray
    if (rayLength < flt_epsilon) {
        // Check if point is inside AABB
        if (p1.x >= a.lowerBound.x and p1.x <= a.upperBound.x and p1.y >= a.lowerBound.y and p1.y <= a.upperBound.y and
            p1.z >= a.lowerBound.z and p1.z <= a.upperBound.z)
        {
            minFraction.* = 0.0;
            maxFraction.* = 0.0;
            return true;
        }

        return false;
    }

    const rayDir = c.b3MulSV(1.0 / rayLength, d);

    // Slab method for ray-AABB intersection
    var tMin: f32 = 0.0;
    var tMax = rayLength;

    // x, y, then z: the C repeats this block per axis
    inline for (.{ "x", "y", "z" }) |axis| {
        const rayComponent = @field(rayDir, axis);
        const rayStart = @field(p1, axis);
        const boxMin = @field(a.lowerBound, axis);
        const boxMax = @field(a.upperBound, axis);

        if (c.b3AbsFloat(rayComponent) < flt_epsilon) {
            // Ray is parallel to slab, check if ray origin is within slab
            if (rayStart < boxMin or rayStart > boxMax) {
                return false;
            }
        } else {
            // Compute intersection distances
            var t1 = (boxMin - rayStart) / rayComponent;
            var t2 = (boxMax - rayStart) / rayComponent;

            // Ensure t1 <= t2
            if (t1 > t2) {
                std.mem.swap(f32, &t1, &t2);
            }

            // Update intersection interval
            tMin = c.b3MaxFloat(tMin, t1);
            tMax = c.b3MinFloat(tMax, t2);

            // Check for no intersection
            if (tMin > tMax) {
                return false;
            }
        }
    }

    // Check if intersection is behind ray start
    if (tMax < 0.0) {
        return false;
    }

    // Convert distances to fractions
    minFraction.* = c.b3ClampFloat(tMin / rayLength, 0.0, 1.0);
    maxFraction.* = c.b3ClampFloat(tMax / rayLength, 0.0, 1.0);

    return true;
}
