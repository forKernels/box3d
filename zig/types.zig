//! Port of src/types.c: the default definitions.
const base = @import("base.zig");
const c = base.c;

pub export fn b3GetTaskTypeName(taskType: c.b3TaskType) [*c]const u8 {
    return switch (taskType) {
        c.b3_taskPairs => "pairs",
        c.b3_taskCollide => "collide",
        c.b3_taskTreeRebuild => "tree",
        c.b3_taskIslandSplit => "split",
        c.b3_taskSolver => "solve",
        c.b3_taskFinalize => "finalize",
        c.b3_taskContinuous => "continuous",
        c.b3_taskSensors => "sensors",
        else => "",
    };
}

pub export fn b3DefaultWorldDef() c.b3WorldDef {
    const lengthUnits = c.b3GetLengthUnitsPerMeter();

    var def: c.b3WorldDef = .{};
    def.gravity.x = 0.0;
    def.gravity.y = -10.0;
    def.hitEventThreshold = 1.0 * lengthUnits;
    def.restitutionThreshold = 1.0 * lengthUnits;
    def.restitutionIterations = 2;
    def.enableRestitutionPropagation = false;
    def.contactSpeed = 3.0 * lengthUnits;
    def.contactHertz = 30.0;
    def.contactDampingRatio = 10.0;

    // 400 meters per second, faster than the speed of sound
    def.maximumLinearSpeed = 400.0 * lengthUnits;

    def.isotropicInertiaTolerance = 0.2;

    def.enableSleep = true;
    def.enableContinuous = true;
    def.internalValue = c.B3_SECRET_COOKIE;
    return def;
}

pub export fn b3DefaultBodyDef() c.b3BodyDef {
    var def: c.b3BodyDef = .{};
    def.type = c.b3_staticBody;
    def.rotation = c.b3Quat_identity;
    def.sleepThreshold = 0.05 * c.b3GetLengthUnitsPerMeter();
    def.safetyFactor = 0.5;
    def.gravityScale = 1.0;
    def.enableSleep = true;
    def.isAwake = true;
    def.isEnabled = true;
    def.enableContactRecycling = true;
    def.internalValue = c.B3_SECRET_COOKIE;
    return def;
}

pub export fn b3DefaultFilter() c.b3Filter {
    return .{ .categoryBits = c.B3_DEFAULT_CATEGORY_BITS, .maskBits = c.B3_DEFAULT_MASK_BITS, .groupIndex = 0 };
}

pub export fn b3DefaultQueryFilter() c.b3QueryFilter {
    return .{ .categoryBits = c.B3_DEFAULT_CATEGORY_BITS, .maskBits = c.B3_DEFAULT_MASK_BITS, .id = 0, .name = null };
}

pub export fn b3DefaultSurfaceMaterial() c.b3SurfaceMaterial {
    var surfaceMaterial: c.b3SurfaceMaterial = .{};
    surfaceMaterial.friction = 0.6;
    return surfaceMaterial;
}

pub export fn b3DefaultHeightFieldDef() c.b3HeightFieldDef {
    var def: c.b3HeightFieldDef = .{};

    // A zeroed scale multiplies every AABB bound and every triangle coordinate by zero,
    // collapsing the field onto the origin. The header states scale must be positive; this
    // is the value that satisfies it.
    def.scale = .{ .x = 1.0, .y = 1.0, .z = 1.0 };

    return def;
}

pub export fn b3DefaultShapeDef() c.b3ShapeDef {
    const lengthUnits = c.b3GetLengthUnitsPerMeter();

    var def: c.b3ShapeDef = .{};
    def.baseMaterial = b3DefaultSurfaceMaterial();
    // density of water
    def.density = 1000.0 / (lengthUnits * lengthUnits * lengthUnits);
    def.explosionScale = 1.0;
    def.filter = b3DefaultFilter();
    def.updateBodyMass = true;
    def.invokeContactCreation = true;
    def.enableSpeculativeContact = true;
    def.internalValue = c.B3_SECRET_COOKIE;
    return def;
}

fn emptyDrawShape(_: ?*anyopaque, _: c.b3WorldTransform, _: c.b3HexColor, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawSegment(_: c.b3Pos, _: c.b3Pos, _: c.b3HexColor, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawTransform(_: c.b3WorldTransform, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawPoint(_: c.b3Pos, _: f32, _: c.b3HexColor, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawSphere(_: c.b3Pos, _: f32, _: c.b3HexColor, _: f32, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawCapsule(_: c.b3Pos, _: c.b3Pos, _: f32, _: c.b3HexColor, _: f32, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawBounds(_: c.b3AABB, _: c.b3HexColor, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawBox(_: c.b3Vec3, _: c.b3WorldTransform, _: c.b3HexColor, _: ?*anyopaque) callconv(.c) void {}
fn emptyDrawString(_: c.b3Pos, _: [*c]const u8, _: c.b3HexColor, _: ?*anyopaque) callconv(.c) void {}

pub export fn b3DefaultDebugDraw() c.b3DebugDraw {
    var draw: c.b3DebugDraw = .{};

    // These allow the user to skip some implementations and not hit null exceptions.
    draw.DrawShapeFcn = emptyDrawShape;
    draw.DrawSegmentFcn = emptyDrawSegment;
    draw.DrawTransformFcn = emptyDrawTransform;
    draw.DrawPointFcn = emptyDrawPoint;
    draw.DrawSphereFcn = emptyDrawSphere;
    draw.DrawCapsuleFcn = emptyDrawCapsule;
    draw.DrawBoundsFcn = emptyDrawBounds;
    draw.DrawBoxFcn = emptyDrawBox;
    draw.DrawStringFcn = emptyDrawString;

    // Not too small, not too big.
    const h = 100.0 * c.b3GetLengthUnitsPerMeter();
    draw.drawingBounds = .{
        .lowerBound = .{ .x = -h, .y = -h, .z = -h },
        .upperBound = .{ .x = h, .y = h, .z = h },
    };

    draw.jointScale = 1.0;
    draw.forceScale = 0.001;

    return draw;
}
