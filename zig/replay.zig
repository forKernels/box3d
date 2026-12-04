//! Port of src/replay.c: the recording reader, the per-op dispatch that re-issues each recorded
//! call against a replay world, and the b3RecPlayer (stepping, keyframes, seeking, query overlay).
//! The dispatch switch is generated from recording_ops.zig. Of the 185 ops, 148 forward their args
//! straight to the API call the op is named after (`forward`); the rest are hand-written below.
const std = @import("std");
const base = @import("base.zig");
const c = base.c;
const ops = @import("recording_ops.zig");
const verstable = @import("verstable.zig");

const Reader = c.b3RecReader;
const Player = c.b3RecPlayer;
const Hit = c.b3RecRecordedHit;
const DrawQuery = c.b3RecDrawQuery;
const Slot = c.b3RegistrySlot;

/// Element i of a C array as a plain pointer (`&p[i]` on a [*c] pointer is allowzero).
fn elem(p: anytype, i: anytype) *@typeInfo(@TypeOf(p)).pointer.child {
    return p + @as(usize, @intCast(i));
}

// Read primitives

fn check(rdr: *Reader, size: c_int) void {
    if (size < 0 or @as(i64, rdr.cursor) + size > rdr.size) rdr.ok = false;
}

/// Raw struct bytes; zeroed on a short read.
fn readBlob(rdr: *Reader, comptime T: type) T {
    var v: T = undefined;
    check(rdr, @sizeOf(T));
    if (!rdr.ok) return std.mem.zeroes(T);
    @memcpy(std.mem.asBytes(&v), rdr.data[@intCast(rdr.cursor)..][0..@sizeOf(T)]);
    rdr.cursor += @sizeOf(T);
    return v;
}

fn readLittle(rdr: *Reader, comptime T: type) T {
    check(rdr, @divExact(@typeInfo(T).int.bits, 8));
    if (!rdr.ok) return 0;
    const n = @divExact(@typeInfo(T).int.bits, 8);
    const v = std.mem.readInt(T, rdr.data[@intCast(rdr.cursor)..][0..n], .little);
    rdr.cursor += n;
    return v;
}

pub export fn b3RecR_U8(rdr: *Reader) u8 {
    return readLittle(rdr, u8);
}

pub export fn b3RecR_U16(rdr: *Reader) u16 {
    return readLittle(rdr, u16);
}

pub export fn b3RecR_U24(rdr: *Reader) u32 {
    return readLittle(rdr, u24);
}

pub export fn b3RecR_U32(rdr: *Reader) u32 {
    return readLittle(rdr, u32);
}

pub export fn b3RecR_U64(rdr: *Reader) u64 {
    return readLittle(rdr, u64);
}

pub export fn b3RecR_I32(rdr: *Reader) i32 {
    return @bitCast(b3RecR_U32(rdr));
}

pub export fn b3RecR_F32(rdr: *Reader) f32 {
    return @bitCast(b3RecR_U32(rdr));
}

pub export fn b3RecR_F64(rdr: *Reader) f64 {
    return @bitCast(b3RecR_U64(rdr));
}

pub export fn b3RecR_BOOL(rdr: *Reader) bool {
    return b3RecR_U8(rdr) != 0;
}

pub export fn b3RecR_VEC3(rdr: *Reader) c.b3Vec3 {
    var v: c.b3Vec3 = undefined;
    v.x = b3RecR_F32(rdr);
    v.y = b3RecR_F32(rdr);
    v.z = b3RecR_F32(rdr);
    return v;
}

pub export fn b3RecR_QUAT(rdr: *Reader) c.b3Quat {
    var q: c.b3Quat = undefined;
    q.v.x = b3RecR_F32(rdr);
    q.v.y = b3RecR_F32(rdr);
    q.v.z = b3RecR_F32(rdr);
    q.s = b3RecR_F32(rdr);
    return q;
}

pub export fn b3RecR_TRANSFORM(rdr: *Reader) c.b3Transform {
    var t: c.b3Transform = undefined;
    t.p = b3RecR_VEC3(rdr);
    t.q = b3RecR_QUAT(rdr);
    return t;
}

/// Doubles in large-world mode (BOX3D_DOUBLE_PRECISION), else floats; mirrors b3RecW_POSITION.
pub export fn b3RecR_POSITION(rdr: *Reader) c.b3Pos {
    const scalar = if (@FieldType(c.b3Pos, "x") == f64) b3RecR_F64 else b3RecR_F32;
    var p: c.b3Pos = undefined;
    p.x = scalar(rdr);
    p.y = scalar(rdr);
    p.z = scalar(rdr);
    return p;
}

pub export fn b3RecR_WORLDXF(rdr: *Reader) c.b3WorldTransform {
    var t: c.b3WorldTransform = undefined;
    t.p = b3RecR_POSITION(rdr);
    t.q = b3RecR_QUAT(rdr);
    return t;
}

pub export fn b3RecR_MATRIX3(rdr: *Reader) c.b3Matrix3 {
    var m: c.b3Matrix3 = undefined;
    m.cx = b3RecR_VEC3(rdr);
    m.cy = b3RecR_VEC3(rdr);
    m.cz = b3RecR_VEC3(rdr);
    return m;
}

pub export fn b3RecR_AABB(rdr: *Reader) c.b3AABB {
    var v: c.b3AABB = undefined;
    v.lowerBound = b3RecR_VEC3(rdr);
    v.upperBound = b3RecR_VEC3(rdr);
    return v;
}

pub export fn b3RecR_QUERYFILTER(rdr: *Reader) c.b3QueryFilter {
    // id and name are not on the wire here, they ride the separate QueryTag op. Start from the default
    // so they keep the untagged sentinel instead of garbage.
    var f = c.b3DefaultQueryFilter();
    f.categoryBits = b3RecR_U64(rdr);
    f.maskBits = b3RecR_U64(rdr);
    return f;
}

/// Reserve reader scratch for a count taken from an untrusted file. Every recorded element
/// consumes at least one byte, so a valid count can never exceed the bytes left in the file.
/// Reject anything larger (or negative, or that would overflow the byte size) by failing the read
/// rather than allocating wildly. A grow keeps the old contents so callers can accumulate across
/// reserves, as the collide-mover dispatcher does one shape group at a time.
fn reserveScratch(rdr: *Reader, data: anytype, cap: *c_int, need: c_int) bool {
    const T = @typeInfo(@TypeOf(data.*)).pointer.child;
    const elemSize: c_int = @sizeOf(T);
    const remaining = rdr.size - rdr.cursor;
    if (need < 0 or remaining < 0 or need > remaining or need > @divTrunc(std.math.maxInt(c_int), elemSize)) {
        rdr.ok = false;
        return false;
    }
    if (need <= cap.*) return true;
    const newCap = if (need <= @divTrunc(std.math.maxInt(c_int), elemSize) - 8) need + 8 else need;
    const grown: [*c]T = @ptrCast(@alignCast(c.b3Alloc(@as(usize, @intCast(newCap)) * @sizeOf(T))));
    if (data.* != null) {
        const old: usize = @intCast(cap.*);
        @memcpy(grown[0..old], data.*[0..old]);
        c.b3Free(data.*, old * @sizeOf(T));
    }
    data.* = grown;
    cap.* = newCap;
    return true;
}

/// Variable length, mirrors b3RecW_SHAPEPROXY: count, count points, radius. The decoded proxy borrows
/// the reader's scratch for its point cloud, valid until the next proxy read.
pub export fn b3RecR_SHAPEPROXY(rdr: *Reader) c.b3ShapeProxy {
    var p = std.mem.zeroes(c.b3ShapeProxy);
    var count = b3RecR_I32(rdr);
    if (count < 0) count = 0;
    if (count > c.B3_MAX_SHAPE_CAST_POINTS) count = c.B3_MAX_SHAPE_CAST_POINTS;
    if (count > 0 and reserveScratch(rdr, &rdr.proxyScratch, &rdr.proxyScratchCap, count)) {
        for (0..@intCast(count)) |i| rdr.proxyScratch[i] = b3RecR_VEC3(rdr);
        p.points = rdr.proxyScratch;
        p.count = count;
    }
    p.radius = b3RecR_F32(rdr);
    return p;
}

pub export fn b3RecR_TREESTATS(rdr: *Reader) c.b3TreeStats {
    var v: c.b3TreeStats = undefined;
    v.nodeVisits = b3RecR_I32(rdr);
    v.leafVisits = b3RecR_I32(rdr);
    return v;
}

pub export fn b3RecR_RAYRESULT(rdr: *Reader) c.b3RayResult {
    var v = std.mem.zeroes(c.b3RayResult);
    // shapeId keeps the recorded world0; retarget is applied at compare time
    v.shapeId = b3RecR_SHAPEID(rdr);
    v.point = b3RecR_POSITION(rdr);
    v.normal = b3RecR_VEC3(rdr);
    v.userMaterialId = b3RecR_U64(rdr);
    v.fraction = b3RecR_F32(rdr);
    v.triangleIndex = b3RecR_I32(rdr);
    v.childIndex = b3RecR_I32(rdr);
    v.hit = b3RecR_BOOL(rdr);
    return v;
}

pub export fn b3RecR_PLANERESULT(rdr: *Reader) c.b3PlaneResult {
    var v: c.b3PlaneResult = undefined;
    v.plane.normal = b3RecR_VEC3(rdr);
    v.plane.offset = b3RecR_F32(rdr);
    v.point = b3RecR_VEC3(rdr);
    v.triangleIndex = b3RecR_I32(rdr);
    v.childIndex = b3RecR_I32(rdr);
    v.materialIndex = b3RecR_I32(rdr);
    return v;
}

pub export fn b3RecR_WORLDID(rdr: *Reader) c.b3WorldId {
    return c.b3LoadWorldId(b3RecR_U32(rdr));
}

pub export fn b3RecR_BODYID(rdr: *Reader) c.b3BodyId {
    return c.b3LoadBodyId(b3RecR_U64(rdr));
}

pub export fn b3RecR_SHAPEID(rdr: *Reader) c.b3ShapeId {
    return c.b3LoadShapeId(b3RecR_U64(rdr));
}

pub export fn b3RecR_JOINTID(rdr: *Reader) c.b3JointId {
    return c.b3LoadJointId(b3RecR_U64(rdr));
}

pub export fn b3RecR_SPHERE(rdr: *Reader) c.b3Sphere {
    return readBlob(rdr, c.b3Sphere);
}

pub export fn b3RecR_CAPSULE(rdr: *Reader) c.b3Capsule {
    return readBlob(rdr, c.b3Capsule);
}

pub export fn b3RecR_GEOMID(rdr: *Reader) u32 {
    return b3RecR_U32(rdr);
}

pub export fn b3RecR_FILTER(rdr: *Reader) c.b3Filter {
    var f: c.b3Filter = undefined;
    f.categoryBits = b3RecR_U64(rdr);
    f.maskBits = b3RecR_U64(rdr);
    f.groupIndex = b3RecR_I32(rdr);
    return f;
}

pub export fn b3RecR_MATERIAL(rdr: *Reader) c.b3SurfaceMaterial {
    var m = c.b3DefaultSurfaceMaterial();
    m.friction = b3RecR_F32(rdr);
    m.restitution = b3RecR_F32(rdr);
    m.rollingResistance = b3RecR_F32(rdr);
    m.tangentVelocity = b3RecR_VEC3(rdr);
    m.userMaterialId = b3RecR_U64(rdr);
    m.customColor = b3RecR_U32(rdr);
    return m;
}

pub export fn b3RecR_MASSDATA(rdr: *Reader) c.b3MassData {
    var md: c.b3MassData = undefined;
    md.mass = b3RecR_F32(rdr);
    md.center = b3RecR_VEC3(rdr);
    md.inertia = b3RecR_MATRIX3(rdr);
    return md;
}

/// Rotating set of string buffers, valid until the next 4 STR reads. Names longer than
/// B3_MAX_NAME_LENGTH are cut short; the stream still skips the full length.
pub export fn b3RecR_STR(rdr: *Reader) [*c]const u8 {
    const buf = &rdr.stringBuffers[@intCast(rdr.nextString)];
    rdr.nextString = (rdr.nextString + 1) & 3;

    const len = b3RecR_U16(rdr);
    if (len == 0xFFFF) return null;

    const n: usize = @min(len, c.B3_MAX_NAME_LENGTH);
    check(rdr, len);
    if (rdr.ok and n > 0) @memcpy(buf[0..n], rdr.data[@intCast(rdr.cursor)..][0..n]);
    rdr.cursor += len;
    buf[n] = 0;
    return buf;
}

// Def readers: start from b3Default*Def() then overlay each serialized field
// in the exact order the writer produced them.

pub export fn b3RecR_EXPLOSIONDEF(rdr: *Reader) c.b3ExplosionDef {
    var def = c.b3DefaultExplosionDef();
    def.maskBits = b3RecR_U64(rdr);
    def.position = b3RecR_POSITION(rdr);
    def.radius = b3RecR_F32(rdr);
    def.falloff = b3RecR_F32(rdr);
    def.impulsePerArea = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_BODYDEF(rdr: *Reader) c.b3BodyDef {
    var def = c.b3DefaultBodyDef();
    def.type = @bitCast(b3RecR_I32(rdr));
    def.position = b3RecR_POSITION(rdr);
    def.rotation = b3RecR_QUAT(rdr);
    def.linearVelocity = b3RecR_VEC3(rdr);
    def.angularVelocity = b3RecR_VEC3(rdr);
    def.linearDamping = b3RecR_F32(rdr);
    def.angularDamping = b3RecR_F32(rdr);
    def.gravityScale = b3RecR_F32(rdr);
    def.sleepThreshold = b3RecR_F32(rdr);
    def.safetyFactor = b3RecR_F32(rdr);
    def.name = b3RecR_STR(rdr);
    _ = b3RecR_U64(rdr); // userData placeholder
    def.fixedRotation = b3RecR_BOOL(rdr);
    def.enableSleep = b3RecR_BOOL(rdr);
    def.isAwake = b3RecR_BOOL(rdr);
    def.isBullet = b3RecR_BOOL(rdr);
    def.isEnabled = b3RecR_BOOL(rdr);
    def.allowFastRotation = b3RecR_BOOL(rdr);
    def.enableContactRecycling = b3RecR_BOOL(rdr);
    def.userData = null;
    return def;
}

pub export fn b3RecR_SHAPEDEF(rdr: *Reader) c.b3ShapeDef {
    var def = c.b3DefaultShapeDef();

    def.name = b3RecR_STR(rdr);
    _ = b3RecR_U64(rdr); // userData placeholder

    var matCount = b3RecR_I32(rdr);
    if (matCount < 0) matCount = 0;
    if (matCount > 0 and reserveScratch(rdr, &rdr.matScratch, &rdr.matScratchCap, matCount)) {
        for (0..@intCast(matCount)) |i| rdr.matScratch[i] = b3RecR_MATERIAL(rdr);
        def.materials = rdr.matScratch;
        def.materialCount = matCount;
    } else {
        for (0..@intCast(matCount)) |_| _ = b3RecR_MATERIAL(rdr);
        def.materials = null;
        def.materialCount = 0;
    }

    def.baseMaterial = b3RecR_MATERIAL(rdr);
    def.density = b3RecR_F32(rdr);
    def.explosionScale = b3RecR_F32(rdr);
    def.filter = b3RecR_FILTER(rdr);
    def.enableCustomFiltering = b3RecR_BOOL(rdr);
    def.isSensor = b3RecR_BOOL(rdr);
    def.enableSensorEvents = b3RecR_BOOL(rdr);
    def.enableContactEvents = b3RecR_BOOL(rdr);
    def.enableHitEvents = b3RecR_BOOL(rdr);
    def.enablePreSolveEvents = b3RecR_BOOL(rdr);
    def.invokeContactCreation = b3RecR_BOOL(rdr);
    def.updateBodyMass = b3RecR_BOOL(rdr);
    def.enableSpeculativeContact = b3RecR_BOOL(rdr);
    def.userData = null;
    return def;
}

/// Shared base for all joint defs. Body ids come in with recorded world0; callers remap them.
fn jointBase(rdr: *Reader, b: *c.b3JointDef) void {
    _ = b3RecR_U64(rdr); // userData
    b.bodyIdA = b3RecR_BODYID(rdr);
    b.bodyIdB = b3RecR_BODYID(rdr);
    b.localFrameA = b3RecR_TRANSFORM(rdr);
    b.localFrameB = b3RecR_TRANSFORM(rdr);
    b.forceThreshold = b3RecR_F32(rdr);
    b.torqueThreshold = b3RecR_F32(rdr);
    b.constraintHertz = b3RecR_F32(rdr);
    b.constraintDampingRatio = b3RecR_F32(rdr);
    b.drawScale = b3RecR_F32(rdr);
    b.collideConnected = b3RecR_BOOL(rdr);
    b.userData = null;
}

pub export fn b3RecR_PARALLELJOINTDEF(rdr: *Reader) c.b3ParallelJointDef {
    var def = c.b3DefaultParallelJointDef();
    jointBase(rdr, &def.base);
    def.hertz = b3RecR_F32(rdr);
    def.dampingRatio = b3RecR_F32(rdr);
    def.maxTorque = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_MOTIONLOCKJOINTDEF(rdr: *Reader) c.b3MotionLockJointDef {
    var def = c.b3DefaultMotionLockJointDef();
    jointBase(rdr, &def.base);
    def.lockLinearX = b3RecR_BOOL(rdr);
    def.lockLinearY = b3RecR_BOOL(rdr);
    def.lockLinearZ = b3RecR_BOOL(rdr);
    def.lockAngularXY = b3RecR_BOOL(rdr);
    return def;
}

pub export fn b3RecR_DISTANCEJOINTDEF(rdr: *Reader) c.b3DistanceJointDef {
    var def = c.b3DefaultDistanceJointDef();
    jointBase(rdr, &def.base);
    def.length = b3RecR_F32(rdr);
    def.enableSpring = b3RecR_BOOL(rdr);
    def.lowerSpringForce = b3RecR_F32(rdr);
    def.upperSpringForce = b3RecR_F32(rdr);
    def.hertz = b3RecR_F32(rdr);
    def.dampingRatio = b3RecR_F32(rdr);
    def.enableLimit = b3RecR_BOOL(rdr);
    def.minLength = b3RecR_F32(rdr);
    def.maxLength = b3RecR_F32(rdr);
    def.enableMotor = b3RecR_BOOL(rdr);
    def.maxMotorForce = b3RecR_F32(rdr);
    def.motorSpeed = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_FILTERJOINTDEF(rdr: *Reader) c.b3FilterJointDef {
    var def = c.b3DefaultFilterJointDef();
    jointBase(rdr, &def.base);
    return def;
}

pub export fn b3RecR_MOTORJOINTDEF(rdr: *Reader) c.b3MotorJointDef {
    var def = c.b3DefaultMotorJointDef();
    jointBase(rdr, &def.base);
    def.linearVelocity = b3RecR_VEC3(rdr);
    def.maxVelocityForce = b3RecR_F32(rdr);
    def.angularVelocity = b3RecR_VEC3(rdr);
    def.maxVelocityTorque = b3RecR_F32(rdr);
    def.linearHertz = b3RecR_F32(rdr);
    def.linearDampingRatio = b3RecR_F32(rdr);
    def.maxSpringForce = b3RecR_F32(rdr);
    def.angularHertz = b3RecR_F32(rdr);
    def.angularDampingRatio = b3RecR_F32(rdr);
    def.maxSpringTorque = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_PRISMATICJOINTDEF(rdr: *Reader) c.b3PrismaticJointDef {
    var def = c.b3DefaultPrismaticJointDef();
    jointBase(rdr, &def.base);
    def.enableSpring = b3RecR_BOOL(rdr);
    def.hertz = b3RecR_F32(rdr);
    def.dampingRatio = b3RecR_F32(rdr);
    def.targetTranslation = b3RecR_F32(rdr);
    def.enableLimit = b3RecR_BOOL(rdr);
    def.lowerTranslation = b3RecR_F32(rdr);
    def.upperTranslation = b3RecR_F32(rdr);
    def.enableMotor = b3RecR_BOOL(rdr);
    def.maxMotorForce = b3RecR_F32(rdr);
    def.motorSpeed = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_REVOLUTEJOINTDEF(rdr: *Reader) c.b3RevoluteJointDef {
    var def = c.b3DefaultRevoluteJointDef();
    jointBase(rdr, &def.base);
    def.targetAngle = b3RecR_F32(rdr);
    def.enableSpring = b3RecR_BOOL(rdr);
    def.hertz = b3RecR_F32(rdr);
    def.dampingRatio = b3RecR_F32(rdr);
    def.maxSpringTorque = b3RecR_F32(rdr);
    def.enableLimit = b3RecR_BOOL(rdr);
    def.lowerAngle = b3RecR_F32(rdr);
    def.upperAngle = b3RecR_F32(rdr);
    def.enableMotor = b3RecR_BOOL(rdr);
    def.maxMotorTorque = b3RecR_F32(rdr);
    def.motorSpeed = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_SPHERICALJOINTDEF(rdr: *Reader) c.b3SphericalJointDef {
    var def = c.b3DefaultSphericalJointDef();
    jointBase(rdr, &def.base);
    def.enableSpring = b3RecR_BOOL(rdr);
    def.hertz = b3RecR_F32(rdr);
    def.dampingRatio = b3RecR_F32(rdr);
    def.targetRotation = b3RecR_QUAT(rdr);
    def.enableConeLimit = b3RecR_BOOL(rdr);
    def.coneAngle = b3RecR_F32(rdr);
    def.enableTwistLimit = b3RecR_BOOL(rdr);
    def.lowerTwistAngle = b3RecR_F32(rdr);
    def.upperTwistAngle = b3RecR_F32(rdr);
    def.enableMotor = b3RecR_BOOL(rdr);
    def.maxMotorTorque = b3RecR_F32(rdr);
    def.motorVelocity = b3RecR_VEC3(rdr);
    return def;
}

pub export fn b3RecR_WELDJOINTDEF(rdr: *Reader) c.b3WeldJointDef {
    var def = c.b3DefaultWeldJointDef();
    jointBase(rdr, &def.base);
    def.linearHertz = b3RecR_F32(rdr);
    def.angularHertz = b3RecR_F32(rdr);
    def.linearDampingRatio = b3RecR_F32(rdr);
    def.angularDampingRatio = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_WHEELJOINTDEF(rdr: *Reader) c.b3WheelJointDef {
    var def = c.b3DefaultWheelJointDef();
    jointBase(rdr, &def.base);
    def.enableSuspensionSpring = b3RecR_BOOL(rdr);
    def.suspensionHertz = b3RecR_F32(rdr);
    def.suspensionDampingRatio = b3RecR_F32(rdr);
    def.enableSuspensionLimit = b3RecR_BOOL(rdr);
    def.lowerSuspensionLimit = b3RecR_F32(rdr);
    def.upperSuspensionLimit = b3RecR_F32(rdr);
    def.enableSpinMotor = b3RecR_BOOL(rdr);
    def.maxSpinTorque = b3RecR_F32(rdr);
    def.spinSpeed = b3RecR_F32(rdr);
    def.enableSteering = b3RecR_BOOL(rdr);
    def.steeringHertz = b3RecR_F32(rdr);
    def.steeringDampingRatio = b3RecR_F32(rdr);
    def.targetSteeringAngle = b3RecR_F32(rdr);
    def.maxSteeringTorque = b3RecR_F32(rdr);
    def.enableSteeringLimit = b3RecR_BOOL(rdr);
    def.lowerSteeringLimit = b3RecR_F32(rdr);
    def.upperSteeringLimit = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_MOVERJOINTDEF(rdr: *Reader) c.b3MoverJointDef {
    var def = c.b3DefaultMoverJointDef();
    jointBase(rdr, &def.base);
    def.linearVelocity = b3RecR_VEC3(rdr);
    def.maxForce = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_POGOJOINTDEF(rdr: *Reader) c.b3PogoJointDef {
    var def = c.b3DefaultPogoJointDef();
    jointBase(rdr, &def.base);
    def.normal = b3RecR_VEC3(rdr);
    def.hertz = b3RecR_F32(rdr);
    def.dampingRatio = b3RecR_F32(rdr);
    def.restLength = b3RecR_F32(rdr);
    def.maxTensionForce = b3RecR_F32(rdr);
    def.maxCompressionForce = b3RecR_F32(rdr);
    def.impulse = b3RecR_F32(rdr);
    def.velocity = b3RecR_F32(rdr);
    return def;
}

pub export fn b3RecR_TIREJOINTDEF(rdr: *Reader) c.b3TireJointDef {
    var def = c.b3DefaultTireJointDef();
    jointBase(rdr, &def.base);
    def.normal = b3RecR_VEC3(rdr);
    def.radius = b3RecR_F32(rdr);
    def.halfWidth = b3RecR_F32(rdr);
    def.maxSuspensionLength = b3RecR_F32(rdr);
    def.restLength = b3RecR_F32(rdr);
    def.suspensionHertz = b3RecR_F32(rdr);
    def.suspensionDampingRatio = b3RecR_F32(rdr);
    def.bumpDampingRatio = b3RecR_F32(rdr);
    def.maxSuspensionForce = b3RecR_F32(rdr);
    def.bumpStopHertz = b3RecR_F32(rdr);
    def.bumpStopDampingRatio = b3RecR_F32(rdr);
    def.lateralFriction = b3RecR_F32(rdr);
    def.rollingFriction = b3RecR_F32(rdr);
    def.rollingResistance = b3RecR_F32(rdr);
    def.brakeForce = b3RecR_F32(rdr);
    def.tireForceHeight = b3RecR_F32(rdr);
    def.suspensionImpulse = b3RecR_F32(rdr);
    def.stopImpulse = b3RecR_F32(rdr);
    def.lateralImpulse = b3RecR_F32(rdr);
    def.rollingImpulse = b3RecR_F32(rdr);
    return def;
}

/// b3RecR_<TAG>( rdr ), the ARG( TAG, field ) expansion.
inline fn read(comptime tag: ops.Tag, rdr: *Reader) ops.CType(tag) {
    return @field(@This(), "b3RecR_" ++ @tagName(tag))(rdr);
}

// Id retargeting: replace world0 with the replay world's slot index. Body, shape and joint ids
// share the { index1, world0, generation } shape.

fn retarget(rdr: *const Reader, recorded: anytype) @TypeOf(recorded) {
    var id = recorded;
    id.world0 = @truncate(@as(u32, rdr.replayWorldId.index1) -% 1);
    return id;
}

/// A create op appends the returned id after args. index1 and generation must match;
/// world0 always differs so we ignore it.
fn checkId(rdr: *Reader, kind: [*:0]const u8, got: anytype, rec: @TypeOf(got)) void {
    if (got.index1 != rec.index1 or got.generation != rec.generation) {
        _ = c.printf("b3ReplayFile: %s id mismatch (rec index1=%d gen=%u, got index1=%d gen=%u)\n", kind, @as(c_int, rec.index1), @as(c_uint, rec.generation), @as(c_int, got.index1), @as(c_uint, got.generation));
        rdr.ok = false;
    }
}

pub export fn b3RecGetSlot(rdr: ?*Reader, id: u32, kind: c.b3GeometryKind) ?*Slot {
    const r = rdr orelse return null;
    if (id >= @as(u32, @bitCast(r.slotCount)) or r.slots[id].kind != kind) return null;
    return elem(r.slots, id);
}

/// The registry slot a geometry op names, or null with the read failed.
fn geometrySlot(rdr: *Reader, id: u32, kind: c.b3GeometryKind, label: [*:0]const u8) ?*Slot {
    const slot = b3RecGetSlot(rdr, id, kind);
    if (slot == null) {
        _ = c.printf("b3ReplayFile: %s geometryId %u is invalid\n", label, @as(c_uint, id));
        rdr.ok = false;
    }
    return slot;
}

/// The ops that do more than forward their args to one API call, by op name.
const special = struct {
    pub fn DestroyWorld(_: *const c.b3RecArgs_DestroyWorld, _: *Reader) void {
        // End-of-session marker. The replay world is torn down in b3ValidateReplay, not here.
    }

    pub fn Step(a: *const c.b3RecArgs_Step, rdr: *Reader) void {
        c.b3World_Step(rdr.replayWorldId, a.dt, a.subStepCount);
    }

    pub fn CreateBody(a: *const c.b3RecArgs_CreateBody, rdr: *Reader) void {
        const recId = b3RecR_BODYID(rdr);
        const gotId = c.b3CreateBody(rdr.replayWorldId, &a.def);
        checkId(rdr, "body", gotId, recId);
        if (rdr.owner != null) trackBodyCreate(rdr.owner, gotId);
    }

    pub fn DestroyBody(a: *const c.b3RecArgs_DestroyBody, rdr: *Reader) void {
        const id = retarget(rdr, a.body);
        if (rdr.owner != null) trackBodyDestroy(rdr.owner, id);
        c.b3DestroyBody(id);
    }

    pub fn CreateSphereShape(a: *const c.b3RecArgs_CreateSphereShape, rdr: *Reader) void {
        const recId = b3RecR_SHAPEID(rdr);
        const bodyId = retarget(rdr, a.body);
        const gotId = c.b3CreateSphereShape(bodyId, &a.def, &a.sphere);
        checkId(rdr, "shape", gotId, recId);
    }

    pub fn CreateCapsuleShape(a: *const c.b3RecArgs_CreateCapsuleShape, rdr: *Reader) void {
        const recId = b3RecR_SHAPEID(rdr);
        const bodyId = retarget(rdr, a.body);
        const gotId = c.b3CreateCapsuleShape(bodyId, &a.def, &a.capsule);
        checkId(rdr, "shape", gotId, recId);
    }

    pub fn CreateHullShape(a: *const c.b3RecArgs_CreateHullShape, rdr: *Reader) void {
        const recId = b3RecR_SHAPEID(rdr);
        if (!rdr.ok) return;
        const slot = geometrySlot(rdr, a.geometryId, c.b3_geometryHull, "hull") orelse return;
        const bodyId = retarget(rdr, a.body);
        // Hull is cloned by b3CreateHullShape into the world DB; no caching needed.
        const gotId = c.b3CreateHullShape(bodyId, &a.def, @ptrCast(@alignCast(slot.bytes)));
        checkId(rdr, "shape", gotId, recId);
    }

    pub fn CreateMeshShape(a: *const c.b3RecArgs_CreateMeshShape, rdr: *Reader) void {
        const recId = b3RecR_SHAPEID(rdr);
        if (!rdr.ok) return;
        const slot = geometrySlot(rdr, a.geometryId, c.b3_geometryMesh, "mesh") orelse return;
        const bodyId = retarget(rdr, a.body);
        const gotId = c.b3CreateMeshShape(bodyId, &a.def, @ptrCast(@alignCast(slot.bytes)), a.scale);
        checkId(rdr, "shape", gotId, recId);
    }

    pub fn CreateHeightFieldShape(a: *const c.b3RecArgs_CreateHeightFieldShape, rdr: *Reader) void {
        const recId = b3RecR_SHAPEID(rdr);
        if (!rdr.ok) return;
        const slot = geometrySlot(rdr, a.geometryId, c.b3_geometryHeightField, "heightfield") orelse return;
        const bodyId = retarget(rdr, a.body);
        const gotId = c.b3CreateHeightFieldShape(bodyId, &a.def, @ptrCast(@alignCast(slot.bytes)));
        checkId(rdr, "shape", gotId, recId);
    }

    pub fn CreateCompoundShape(a: *const c.b3RecArgs_CreateCompoundShape, rdr: *Reader) void {
        const recId = b3RecR_SHAPEID(rdr);
        if (!rdr.ok) return;
        const slot = geometrySlot(rdr, a.geometryId, c.b3_geometryCompound, "compound") orelse return;
        const bodyId = retarget(rdr, a.body);
        // b3CreateBakedCompoundShape takes a non-const def pointer, so pass a scratch copy
        var shapeDef = a.def;
        const gotId = c.b3CreateBakedCompoundShape(bodyId, &shapeDef, @ptrCast(@alignCast(slot.bytes)));
        checkId(rdr, "shape", gotId, recId);
    }

    pub fn DestroyShape(a: *const c.b3RecArgs_DestroyShape, rdr: *Reader) void {
        c.b3DestroyShape(retarget(rdr, a.shape), a.updateBodyMass);
    }

    pub fn ShapeSetHull(a: *const c.b3RecArgs_ShapeSetHull, rdr: *Reader) void {
        const slot = geometrySlot(rdr, a.geometryId, c.b3_geometryHull, "hull") orelse return;
        c.b3Shape_SetHull(retarget(rdr, a.shape), @ptrCast(@alignCast(slot.bytes)));
    }

    pub fn ShapeSetMesh(a: *const c.b3RecArgs_ShapeSetMesh, rdr: *Reader) void {
        const slot = geometrySlot(rdr, a.geometryId, c.b3_geometryMesh, "mesh") orelse return;
        c.b3Shape_SetMesh(retarget(rdr, a.shape), @ptrCast(@alignCast(slot.bytes)), a.scale);
    }

    pub fn DestroyJoint(a: *const c.b3RecArgs_DestroyJoint, rdr: *Reader) void {
        c.b3DestroyJoint(retarget(rdr, a.joint), a.wakeAttached);
    }

    pub fn StateHash(a: *const c.b3RecArgs_StateHash, rdr: *Reader) void {
        const world = c.b3GetWorldFromId(rdr.replayWorldId);
        const computed = c.b3HashWorldState(world);
        if (computed != a.hash) {
            _ = c.printf("b3ReplayFile: StateHash mismatch (recorded=0x%llx, computed=0x%llx)\n", @as(c_ulonglong, a.hash), @as(c_ulonglong, computed));
            rdr.diverged = true;
        }
    }

    pub fn RecordingBounds(a: *const c.b3RecArgs_RecordingBounds, rdr: *Reader) void {
        // Primary resolve is the open-time scan, this keeps the value right if it ever moves earlier
        if (rdr.owner != null) rdr.owner.*.bounds = a.bounds;
    }

    pub const QueryOverlapAABB = queryOverlapAABB;
    pub const QueryOverlapShape = queryOverlapShape;
    pub const QueryCastRay = queryCastRay;
    pub const QueryCastShape = queryCastShape;
    pub const QueryCastRayClosest = queryCastRayClosest;
    pub const QueryCastMover = queryCastMover;
    pub const QueryCollideMover = queryCollideMover;

    /// Stash the identity key of the query that immediately follows. Consumed by the next stash.
    pub fn QueryTag(a: *const c.b3RecArgs_QueryTag, rdr: *Reader) void {
        rdr.pendingQueryKey = a.key;
    }
};

/// Joint creates: remap the body ids in the def, then b3Create<Kind>Joint.
fn createJoint(comptime op: ops.Op, a: *const ops.Args(op), rdr: *Reader) void {
    const recId = b3RecR_JOINTID(rdr);
    var def = a.def;
    def.base.bodyIdA = retarget(rdr, def.base.bodyIdA);
    def.base.bodyIdB = retarget(rdr, def.base.bodyIdB);
    checkId(rdr, "joint", @field(c, "b3" ++ op.name)(rdr.replayWorldId, &def), recId);
}

/// The API a forwarding op calls: "BodySetTransform" -> b3Body_SetTransform,
/// "DistanceJointSetLength" -> b3DistanceJoint_SetLength.
fn apiName(comptime name: []const u8) []const u8 {
    for ([_][]const u8{ "World", "Body", "Shape" }) |receiver| {
        if (std.mem.startsWith(u8, name, receiver)) return "b3" ++ receiver ++ "_" ++ name[receiver.len..];
    }
    const end = std.mem.indexOf(u8, name, "Joint").? + "Joint".len;
    return "b3" ++ name[0..end] ++ "_" ++ name[end..];
}

/// One recorded arg as the API parameter type P: by address where the API takes a pointer
/// (WorldExplode's def, ShapeSetSphere's sphere), reinterpreted where an I32 feeds an enum
/// (BodySetType's b3BodyType), else as is.
fn apiArg(comptime P: type, field: anytype) P {
    const F = @TypeOf(field.*);
    if (F == P) return field.*;
    if (@typeInfo(P) == .pointer) return field;
    if (@typeInfo(P) == .int and @typeInfo(F) == .int) return @bitCast(field.*);
    @compileError("no conversion from " ++ @typeName(F) ++ " to " ++ @typeName(P));
}

/// b3<Receiver>_<Verb>( retargeted handle, arg, ... ), the shape of every other dispatcher.
fn forward(comptime op: ops.Op, a: *const ops.Args(op), rdr: *Reader) void {
    comptime for ([_][]const u8{ "Create", "Destroy", "Query" }) |p| {
        if (std.mem.startsWith(u8, op.name, p)) @compileError(op.name ++ " needs a handler in `special`");
    };
    const api = @field(c, apiName(op.name));
    const params = @typeInfo(@TypeOf(api)).@"fn".param_types;
    var args: std.meta.ArgsTuple(@TypeOf(api)) = undefined;
    const receiver = @field(a, op.args[0][1]);
    args[0] = if (op.args[0][0] == .WORLDID) rdr.replayWorldId else retarget(rdr, receiver);
    inline for (op.args[1..], 1..) |arg, i| args[i] = apiArg(params[i].?, &@field(a, arg[1]));
    @call(.auto, api, args);
}

fn handle(comptime op: ops.Op, a: *const ops.Args(op), rdr: *Reader) void {
    if (@hasDecl(special, op.name)) {
        @field(special, op.name)(a, rdr);
    } else if (comptime std.mem.startsWith(u8, op.name, "Create") and std.mem.endsWith(u8, op.name, "Joint")) {
        createJoint(op, a, rdr);
    } else {
        forward(op, a, rdr);
    }
}

// Spatial query replay. The recorded inputs come through the manifest; here the variable-length hit
// tail is read back, the query re-issued against the replay world, and each callback hit compared to
// what was recorded. Any mismatch latches rdr.diverged. When a player owns the reader the hits are
// also stashed for the viewer overlay.

/// Grow the reader's hit scratch to at least n entries, preserving contents. n is bounded by the file
/// size since every recorded hit consumes at least one byte, so a corrupt count fails the read.
pub export fn b3RecEnsureHits(rdr: *Reader, n: c_int) void {
    _ = reserveScratch(rdr, &rdr.hits, &rdr.hitCap, n);
}

/// Bitwise float compare so the determinism check is exact, not within a tolerance.
fn f32Differs(a: f32, b: f32) bool {
    return @as(u32, @bitCast(a)) != @as(u32, @bitCast(b));
}

fn vec3Differs(a: c.b3Vec3, b: c.b3Vec3) bool {
    return f32Differs(a.x, b.x) or f32Differs(a.y, b.y) or f32Differs(a.z, b.z);
}

/// Shared context for the replay trampolines: walks recorded hits in order, flagging any divergence
/// from the re-issued query.
const QueryCtx = struct {
    rdr: *Reader,
    hits: [*c]const Hit,
    count: c_int,
    cursor: c_int = 0,
};

/// Also the mover filter, which has the same bool(shapeId, ctx) type as an overlap callback.
fn replayOverlap(id: c.b3ShapeId, ctx: ?*anyopaque) callconv(.c) bool {
    const rc: *QueryCtx = @ptrCast(@alignCast(ctx));
    if (rc.cursor >= rc.count) {
        rc.rdr.diverged = true;
        return false;
    }
    const h = &rc.hits[@intCast(rc.cursor)];
    rc.cursor += 1;
    if (id.index1 != h.id.index1 or id.generation != h.id.generation) rc.rdr.diverged = true;
    return h.userReturnB;
}

fn replayCast(id: c.b3ShapeId, point: c.b3Pos, normal: c.b3Vec3, fraction: f32, userMaterialId: u64, triangleIndex: c_int, childIndex: c_int, ctx: ?*anyopaque) callconv(.c) f32 {
    const rc: *QueryCtx = @ptrCast(@alignCast(ctx));
    if (rc.cursor >= rc.count) {
        rc.rdr.diverged = true;
        return 0.0;
    }
    const h = &rc.hits[@intCast(rc.cursor)];
    rc.cursor += 1;
    // Positions compared through a full-width delta, truncating both sides would pass vacuously far
    // from the origin.
    if (id.index1 != h.id.index1 or id.generation != h.id.generation or
        vec3Differs(c.b3SubPos(point, h.point), c.b3Vec3_zero) or vec3Differs(normal, h.normal) or
        f32Differs(fraction, h.fraction) or userMaterialId != h.userMaterialId or triangleIndex != h.triangleIndex or
        childIndex != h.childIndex)
    {
        rc.rdr.diverged = true;
    }
    return h.userReturnF;
}

/// 3D delivers a whole shape's planes in one call. The recorded group starts at the cursor with its
/// plane count and user return replicated on each hit, so compare the batch and advance by the
/// recorded count to stay aligned with the stream even when the count itself diverged.
fn replayPlane(id: c.b3ShapeId, planes: [*c]const c.b3PlaneResult, planeCount: c_int, ctx: ?*anyopaque) callconv(.c) bool {
    const rc: *QueryCtx = @ptrCast(@alignCast(ctx));
    if (rc.cursor >= rc.count) {
        rc.rdr.diverged = true;
        return true;
    }
    const head = &rc.hits[@intCast(rc.cursor)];
    const recordedCount = head.planeCount;
    const ret = head.userReturnB;
    if (id.index1 != head.id.index1 or id.generation != head.id.generation or recordedCount != planeCount) {
        rc.rdr.diverged = true;
    }
    const n: usize = @intCast(@max(@min(recordedCount, planeCount), 0));
    for (0..n) |i| {
        const h = &rc.hits[@as(usize, @intCast(rc.cursor)) + i];
        if (vec3Differs(h.plane.plane.normal, planes[i].plane.normal) or
            f32Differs(h.plane.plane.offset, planes[i].plane.offset) or
            vec3Differs(h.plane.point, planes[i].point) or h.plane.triangleIndex != planes[i].triangleIndex or
            h.plane.childIndex != planes[i].childIndex or h.plane.materialIndex != planes[i].materialIndex)
        {
            rc.rdr.diverged = true;
        }
    }
    rc.cursor += recordedCount;
    return ret;
}

/// Copy a decoded proxy's points into a draw record so the overlay does not depend on reader scratch.
fn stashProxy(q: *DrawQuery, proxy: *const c.b3ShapeProxy) void {
    var count = proxy.count;
    if (count > c.B3_MAX_SHAPE_CAST_POINTS) count = c.B3_MAX_SHAPE_CAST_POINTS;
    q.proxyCount = count;
    q.proxyRadius = proxy.radius;
    for (0..@intCast(@max(count, 0))) |i| q.proxyPoints[i] = proxy.points[i];
}

/// Tight world-space bounds of a query's swept geometry, so the viewer can frame any query and not
/// just the overlap AABB. Mover and proxy points are origin relative. A cast sweeps the shape from the
/// origin to origin plus translation. The overlap AABB is already a world-space box.
fn computeQueryBounds(q: *DrawQuery) void {
    if (q.kind == c.B3_RECQ_OVERLAP_AABB) return;

    // Shape points relative to the origin, plus the fattening radius. A ray has no shape, so it falls
    // through to a single point at the origin.
    var local: [c.B3_MAX_SHAPE_CAST_POINTS]c.b3Vec3 = undefined;
    var count: usize = 0;
    var radius: f32 = 0.0;
    switch (q.kind) {
        c.B3_RECQ_CAST_MOVER, c.B3_RECQ_COLLIDE_MOVER => {
            local[0] = q.mover.center1;
            local[1] = q.mover.center2;
            count = 2;
            radius = q.mover.radius;
        },
        c.B3_RECQ_OVERLAP_SHAPE, c.B3_RECQ_CAST_SHAPE => {
            count = @intCast(@max(q.proxyCount, 0));
            for (0..count) |i| local[i] = q.proxyPoints[i];
            radius = q.proxyRadius;
        },
        else => {},
    }
    if (count == 0) {
        local[0] = c.b3Vec3_zero;
        count = 1;
    }

    // Sweep each point across the translation. A non-cast query has zero translation, so both ends
    // coincide and the duplicates fold away.
    const end = c.b3OffsetPos(q.origin, q.translation);
    var world = std.mem.zeroes([2 * c.B3_MAX_SHAPE_CAST_POINTS]c.b3Vec3);
    var n: usize = 0;
    for (local[0..count]) |p| {
        world[n] = c.b3ToVec3(c.b3OffsetPos(q.origin, p));
        world[n + 1] = c.b3ToVec3(c.b3OffsetPos(end, p));
        n += 2;
    }
    q.aabb = c.b3MakeAABB(&world, @intCast(n), radius);
}

/// u32 count then count { shape id, user bool } hits into rdr.hits. Null if the count failed the read.
fn readOverlapHits(rdr: *Reader) ?u32 {
    const n = b3RecR_U32(rdr);
    b3RecEnsureHits(rdr, @bitCast(n));
    if (!rdr.ok) return null;
    for (0..n) |i| {
        rdr.hits[i].id = retarget(rdr, b3RecR_SHAPEID(rdr));
        rdr.hits[i].userReturnB = b3RecR_BOOL(rdr);
    }
    return n;
}

/// u32 count then count cast hits into rdr.hits. Null if the count failed the read.
fn readCastHits(rdr: *Reader) ?u32 {
    const n = b3RecR_U32(rdr);
    b3RecEnsureHits(rdr, @bitCast(n));
    if (!rdr.ok) return null;
    for (0..n) |i| {
        const h = &rdr.hits[i];
        h.id = retarget(rdr, b3RecR_SHAPEID(rdr));
        h.point = b3RecR_POSITION(rdr);
        h.normal = b3RecR_VEC3(rdr);
        h.fraction = b3RecR_F32(rdr);
        h.userMaterialId = b3RecR_U64(rdr);
        h.triangleIndex = b3RecR_I32(rdr);
        h.childIndex = b3RecR_I32(rdr);
        h.userReturnF = b3RecR_F32(rdr);
    }
    return n;
}

fn queryOverlapAABB(a: *const c.b3RecArgs_QueryOverlapAABB, rdr: *Reader) void {
    const n = readOverlapHits(rdr) orelse return;
    _ = b3RecR_TREESTATS(rdr);
    if (!rdr.ok) return;
    var rc: QueryCtx = .{ .rdr = rdr, .hits = rdr.hits, .count = @bitCast(n) };
    _ = c.b3World_OverlapAABB(rdr.replayWorldId, a.aabb, a.filter, replayOverlap, &rc);
    if (rc.cursor != rc.count) rdr.diverged = true;
    if (rdr.owner != null) {
        const q = stashQueryBegin(rdr.owner, c.B3_RECQ_OVERLAP_AABB, rdr.hits, rc.count);
        q.filter = a.filter;
        q.aabb = a.aabb;
        computeQueryBounds(q);
    }
}

fn queryOverlapShape(a: *const c.b3RecArgs_QueryOverlapShape, rdr: *Reader) void {
    const n = readOverlapHits(rdr) orelse return;
    _ = b3RecR_TREESTATS(rdr);
    if (!rdr.ok) return;
    var rc: QueryCtx = .{ .rdr = rdr, .hits = rdr.hits, .count = @bitCast(n) };
    _ = c.b3World_OverlapShape(rdr.replayWorldId, a.origin, &a.proxy, a.filter, replayOverlap, &rc);
    if (rc.cursor != rc.count) rdr.diverged = true;
    if (rdr.owner != null) {
        const q = stashQueryBegin(rdr.owner, c.B3_RECQ_OVERLAP_SHAPE, rdr.hits, rc.count);
        q.filter = a.filter;
        q.origin = a.origin;
        stashProxy(q, &a.proxy);
        computeQueryBounds(q);
    }
}

fn queryCastRay(a: *const c.b3RecArgs_QueryCastRay, rdr: *Reader) void {
    const n = readCastHits(rdr) orelse return;
    _ = b3RecR_TREESTATS(rdr);
    if (!rdr.ok) return;
    var rc: QueryCtx = .{ .rdr = rdr, .hits = rdr.hits, .count = @bitCast(n) };
    _ = c.b3World_CastRay(rdr.replayWorldId, a.origin, a.translation, a.filter, replayCast, &rc);
    if (rc.cursor != rc.count) rdr.diverged = true;
    if (rdr.owner != null) {
        const q = stashQueryBegin(rdr.owner, c.B3_RECQ_CAST_RAY, rdr.hits, rc.count);
        q.filter = a.filter;
        q.origin = a.origin;
        q.translation = a.translation;
        computeQueryBounds(q);
    }
}

fn queryCastShape(a: *const c.b3RecArgs_QueryCastShape, rdr: *Reader) void {
    const n = readCastHits(rdr) orelse return;
    _ = b3RecR_TREESTATS(rdr);
    if (!rdr.ok) return;
    var rc: QueryCtx = .{ .rdr = rdr, .hits = rdr.hits, .count = @bitCast(n) };
    _ = c.b3World_CastShape(rdr.replayWorldId, a.origin, &a.proxy, a.translation, a.filter, replayCast, &rc);
    if (rc.cursor != rc.count) rdr.diverged = true;
    if (rdr.owner != null) {
        const q = stashQueryBegin(rdr.owner, c.B3_RECQ_CAST_SHAPE, rdr.hits, rc.count);
        q.filter = a.filter;
        q.origin = a.origin;
        q.translation = a.translation;
        stashProxy(q, &a.proxy);
        computeQueryBounds(q);
    }
}

fn queryCastRayClosest(a: *const c.b3RecArgs_QueryCastRayClosest, rdr: *Reader) void {
    const rec = b3RecR_RAYRESULT(rdr);
    if (!rdr.ok) return;
    const got = c.b3World_CastRayClosest(rdr.replayWorldId, a.origin, a.translation, a.filter);
    const recId = retarget(rdr, rec.shapeId);
    if (got.hit != rec.hit or
        (got.hit and
            (got.shapeId.index1 != recId.index1 or got.shapeId.generation != recId.generation or
                vec3Differs(c.b3SubPos(got.point, rec.point), c.b3Vec3_zero) or vec3Differs(got.normal, rec.normal) or
                f32Differs(got.fraction, rec.fraction) or got.userMaterialId != rec.userMaterialId)))
    {
        rdr.diverged = true;
    }
    if (rdr.owner != null) {
        // Stash the closest result as a single pooled hit so the shared draw loop renders its point.
        var h = std.mem.zeroes(Hit);
        h.id = recId;
        h.point = rec.point;
        h.normal = rec.normal;
        h.fraction = rec.fraction;
        const q = stashQueryBegin(rdr.owner, c.B3_RECQ_CAST_RAY_CLOSEST, &h, if (rec.hit) 1 else 0);
        q.filter = a.filter;
        q.origin = a.origin;
        q.translation = a.translation;
        q.rayResult = rec;
        computeQueryBounds(q);
    }
}

fn queryCastMover(a: *const c.b3RecArgs_QueryCastMover, rdr: *Reader) void {
    const n = readOverlapHits(rdr) orelse return;
    const recFraction = b3RecR_F32(rdr);
    if (!rdr.ok) return;
    var rc: QueryCtx = .{ .rdr = rdr, .hits = rdr.hits, .count = @bitCast(n) };
    const got = c.b3World_CastMover(rdr.replayWorldId, a.origin, &a.mover, a.translation, a.filter, replayOverlap, &rc);
    if (rc.cursor != rc.count or f32Differs(got, recFraction)) rdr.diverged = true;
    if (rdr.owner != null) {
        const q = stashQueryBegin(rdr.owner, c.B3_RECQ_CAST_MOVER, null, 0);
        q.filter = a.filter;
        q.origin = a.origin;
        q.mover = a.mover;
        q.translation = a.translation;
        q.castFraction = recFraction;
        computeQueryBounds(q);
    }
}

fn queryCollideMover(a: *const c.b3RecArgs_QueryCollideMover, rdr: *Reader) void {
    // Recorded as shapeCount groups, each: shapeId, planeCount, planeCount planes, user return. Flatten
    // into one hit per plane with the group's count and return replicated, so the replay walker can
    // re-group per shape.
    const shapeCount = b3RecR_U32(rdr);
    var total: c_int = 0;
    for (0..shapeCount) |_| {
        const id = retarget(rdr, b3RecR_SHAPEID(rdr));
        var planeCount = b3RecR_I32(rdr);
        if (planeCount < 0) planeCount = 0;
        // Wraps negative on a hostile count, which EnsureHits rejects (int overflow in the C).
        b3RecEnsureHits(rdr, total +% planeCount);
        if (!rdr.ok) return;
        const start: usize = @intCast(total);
        const count: usize = @intCast(planeCount);
        for (start..start + count) |i| rdr.hits[i].plane = b3RecR_PLANERESULT(rdr);
        const ret = b3RecR_BOOL(rdr);
        for (start..start + count) |i| {
            const h = elem(rdr.hits, i);
            h.id = id;
            h.planeCount = planeCount;
            h.userReturnB = ret;
        }
        total += planeCount;
    }
    if (!rdr.ok) return;
    var rc: QueryCtx = .{ .rdr = rdr, .hits = rdr.hits, .count = total };
    c.b3World_CollideMover(rdr.replayWorldId, a.origin, &a.mover, a.filter, replayPlane, &rc);
    if (rc.cursor != total) rdr.diverged = true;
    if (rdr.owner != null) {
        const q = stashQueryBegin(rdr.owner, c.B3_RECQ_COLLIDE_MOVER, rdr.hits, total);
        q.filter = a.filter;
        q.origin = a.origin;
        q.mover = a.mover;
        computeQueryBounds(q);
    }
}

/// An opcode this build does not know: skip its payload.
fn skipUnknown(rdr: *Reader, opcode: u8, payloadSize: u32, payloadStart: c_int) void {
    _ = c.printf("b3ReplayFile: unknown opcode 0x%02X, skipping %u bytes\n", @as(c_uint, opcode), @as(c_uint, payloadSize));
    // payloadStart is in bounds, so size - payloadStart is the bytes left to skip over
    if (payloadSize > @as(u32, @bitCast(rdr.size - payloadStart))) {
        rdr.ok = false;
    } else {
        rdr.cursor = payloadStart + @as(c_int, @intCast(payloadSize));
    }
}

/// Read opcode + u24 payloadSize, read the op's args (the manifest's ARG list), dispatch, skip
/// unknown ops. Returns the opcode dispatched, or -1 when the stream is exhausted or broken.
fn dispatchOne(rdr: *Reader) c_int {
    if (rdr.cursor >= rdr.size or !rdr.ok) return -1;
    const opcode = b3RecR_U8(rdr);
    const payloadSize = b3RecR_U24(rdr);
    if (!rdr.ok) return -1;

    const payloadStart = rdr.cursor;

    switch (opcode) {
        inline else => |code| if (comptime ops.find(code)) |op| {
            var a = std.mem.zeroes(ops.Args(op));
            inline for (op.args) |arg| @field(a, arg[1]) = read(arg[0], rdr);
            if (rdr.ok) handle(op, &a, rdr);
        } else {
            skipUnknown(rdr, opcode, payloadSize, payloadStart);
        },
    }
    return opcode;
}

// Public entry point

pub export fn b3ValidateReplay(data: ?*const anyopaque, size: c_int, workerCount: c_int) bool {
    const player = b3CreatePlayer(data, size, workerCount) orelse return false;

    while (b3RecPlayer_StepFrame(player)) {
        if (player.rdr.diverged) break;
    }

    const ok = player.rdr.ok and player.rdr.diverged == false;
    b3DestroyPlayer(player);
    return ok;
}

// b3RecPlayer implementation

const keyframe_interval_default = 16;
const keyframe_budget_default: usize = 512 * 1024 * 1024;

/// Overflow-safe growth for the player's accumulating arrays. Counts come from the replay itself,
/// not the file, so this only guards the byte-size multiply. Preserves keep elements.
fn grow(data: anytype, capacity: *c_int, need: c_int, keep: c_int) void {
    const T = @typeInfo(@TypeOf(data.*)).pointer.child;
    if (need <= capacity.*) return;
    var newCap: c_int = if (capacity.* == 0) 8 else 2 * capacity.*;
    if (newCap < need) newCap = need;
    const grown: [*c]T = @ptrCast(@alignCast(c.b3Alloc(@as(usize, @intCast(newCap)) * @sizeOf(T))));
    if (data.* != null) {
        if (keep > 0) @memcpy(grown[0..@intCast(keep)], data.*[0..@intCast(keep)]);
        c.b3Free(data.*, @as(usize, @intCast(capacity.*)) * @sizeOf(T));
    }
    data.* = grown;
    capacity.* = newCap;
}

/// Push a draw record for one query and copy its hits into the per-frame store. Ids in hits[] are
/// already remapped to the replay world by the dispatcher.
fn stashQueryBegin(player: *Player, kind: c_int, hits: [*c]const Hit, hitCount: c_int) *DrawQuery {
    grow(&player.frameQueries, &player.frameQueryCap, player.frameQueryCount + 1, player.frameQueryCount);
    const q = elem(player.frameQueries, player.frameQueryCount);
    q.* = std.mem.zeroes(DrawQuery);
    q.kind = kind;
    // Pair the query with the key from its preceding QueryTag op, if any, then clear it so the next
    // untagged query reads 0.
    q.key = player.rdr.pendingQueryKey;
    player.rdr.pendingQueryKey = 0;
    q.hitStart = player.frameHitCount;
    q.hitCount = hitCount;
    grow(&player.frameHits, &player.frameHitCap, player.frameHitCount + hitCount, player.frameHitCount);
    const at: usize = @intCast(player.frameHitCount);
    for (0..@intCast(hitCount)) |i| player.frameHits[at + i] = hits[i];
    player.frameHitCount += hitCount;
    player.frameQueryCount += 1;
    return q;
}

/// Append a created body to the outliner list. Ordinals are creation order and never reused.
fn trackBodyCreate(player: *Player, id: c.b3BodyId) void {
    grow(&player.bodyIds, &player.bodyIdCap, player.bodyIdCount + 1, player.bodyIdCount);
    player.bodyIds[@intCast(player.bodyIdCount)] = id;
    player.bodyIdCount += 1;
}

/// Leave a hole so later ordinals do not shift, keeping a stored selection stable.
fn trackBodyDestroy(player: *Player, id: c.b3BodyId) void {
    for (0..@intCast(player.bodyIdCount)) |i| {
        const b = elem(player.bodyIds, i);
        if (b.index1 == id.index1 and b.world0 == id.world0 and b.generation == id.generation) {
            b.* = c.b3_nullBodyId;
            return;
        }
    }
}

/// Snapshot bodies are restored as a struct image and never hit the CreateBody hook the tracker keys
/// on, so the seed world must be walked once to populate the outliner list. Slot order is stable.
fn seedBodyIds(player: *Player) void {
    const world = c.b3GetWorldFromId(player.rdr.replayWorldId);
    player.bodyIdCount = 0;
    const count = world.*.bodies.count;
    var i: c_int = 0;
    while (i < count) : (i += 1) {
        if (world.*.bodies.data[@intCast(i)].id != i) continue; // free slot
        trackBodyCreate(player, c.b3MakeBodyId(world, i));
    }
}

/// Seed the outliner list from the current world and save it as the frame-0 restore copy.
fn seedFrame0BodyIds(player: *Player) void {
    seedBodyIds(player);
    if (player.frame0BodyIds != null) {
        c.b3Free(player.frame0BodyIds, @as(usize, @intCast(player.frame0BodyIdCount)) * @sizeOf(c.b3BodyId));
        player.frame0BodyIds = null;
    }
    player.frame0BodyIdCount = player.bodyIdCount;
    if (player.bodyIdCount > 0) {
        const n: usize = @intCast(player.bodyIdCount);
        player.frame0BodyIds = @ptrCast(@alignCast(c.b3Alloc(n * @sizeOf(c.b3BodyId))));
        @memcpy(player.frame0BodyIds[0..n], player.bodyIds[0..n]);
    }
}

/// Tag key to tag index, so the viewer resolves a query's caller id and label in O(1) instead of a
/// linear scan over the tag table.
const TagLookup = verstable.Map(u64, u32, verstable.hashInteger, verstable.cmprInteger);

fn freeTags(rdr: *Reader) void {
    if (rdr.tags != null) c.b3Free(rdr.tags, @as(usize, @intCast(rdr.tagCapacity)) * @sizeOf(c.b3RecTag));
    if (rdr.tagMap != null) {
        const map: *TagLookup.Table = @ptrCast(@alignCast(rdr.tagMap));
        TagLookup.cleanup(map);
        c.b3Free(map, @sizeOf(TagLookup.Table));
    }
}

/// The tag a query's key resolves to, if the recording carries one.
fn findTag(rdr: *const Reader, key: u64) ?*const c.b3RecTag {
    if (rdr.tagMap == null) return null;
    const it = TagLookup.get(@ptrCast(@alignCast(rdr.tagMap)), key);
    if (TagLookup.isEnd(it)) return null;
    return elem(rdr.tags, it.data.*.val);
}

/// Read the optional query-tag table trailing the geometry entries: u32 tagCount then per tag
/// { u64 key, u64 id, u16 len, name bytes }. A recording written before the tag table leaves no
/// bytes, so nothing loads. Bounds-checked; tagCount reflects only the tags that fully fit, so a
/// truncated tail loads what it can and reports the real count. `size` is negative when the
/// registry block's own count was corrupt; every read then fails.
fn loadTags(rdr: *Reader, data: [*c]const u8, size: c_int) void {
    var sub = std.mem.zeroes(Reader);
    sub.data = data;
    sub.size = size;
    sub.ok = true;

    const count = b3RecR_U32(&sub);
    if (sub.ok == false or count == 0) return;

    // Each tag is at least 18 bytes (8 key + 8 id + 2 length). Reject a count that cannot fit the
    // remaining bytes so a corrupt table cannot request a wild allocation.
    if (count > @as(usize, @intCast(sub.size - sub.cursor)) / 18) return;

    const tags: [*c]c.b3RecTag = @ptrCast(@alignCast(c.b3Alloc(@as(usize, count) * @sizeOf(c.b3RecTag))));
    @memset(tags[0..count], std.mem.zeroes(c.b3RecTag));

    const map: *TagLookup.Table = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(TagLookup.Table))));
    TagLookup.init(map);

    var loaded: u32 = 0;
    for (0..count) |_| {
        const key = b3RecR_U64(&sub);
        const id = b3RecR_U64(&sub);
        var len = b3RecR_U16(&sub);
        if (sub.ok == false) break;
        if (len == 0xFFFF) len = 0; // a null name is written as 0xFFFF
        if (@as(i64, sub.cursor) + len > sub.size) break;
        const n: usize = @min(len, c.B3_MAX_QUERY_NAME_LENGTH);
        tags[loaded].key = key;
        tags[loaded].id = id;
        if (n > 0) @memcpy(tags[loaded].queryName[0..n], sub.data[@intCast(sub.cursor)..][0..n]);
        tags[loaded].queryName[n] = 0;
        sub.cursor += len;
        _ = TagLookup.insert(map, key, loaded);
        loaded += 1;
    }

    rdr.tags = tags;
    rdr.tagCount = @intCast(loaded);
    rdr.tagCapacity = @intCast(count);
    rdr.tagMap = map;
}

/// Free slots loaded by loadSlots.
fn freeSlots(slots: [*c]Slot, slotCount: c_int) void {
    if (slots == null) return;
    for (slots[0..@intCast(slotCount)]) |*slot| {
        if (slot.bytes != null) c.b3Free(slot.bytes, @intCast(slot.byteCount));
    }
    c.b3Free(slots, @as(usize, @intCast(slotCount)) * @sizeOf(Slot));
}

/// Load the trailing registry block and fill rdr.slots/slotCount, then the optional tag table.
/// Returns true on success, false on a corrupt block. Offsets are byte indices into data.
fn loadSlots(rdr: *Reader, data: [*]const u8, size: c_int, registryOffset: u64, registryByteCount: u64) bool {
    if (registryOffset == 0 or registryByteCount == 0) {
        rdr.slots = null;
        rdr.slotCount = 0;
        return true;
    }

    // The C narrows both to int; registryByteCount is not range-checked before here, so truncate
    // and wrap as it does rather than trap on a hostile file.
    const regStart: c_int = @bitCast(@as(u32, @truncate(registryOffset)));
    const regEnd: c_int = regStart +% @as(c_int, @bitCast(@as(u32, @truncate(registryByteCount))));
    if (regEnd > size) {
        _ = c.printf("b3ReplayFile: registry block out of bounds\n");
        return false;
    }
    if (regStart + 4 > size) {
        _ = c.printf("b3ReplayFile: registry too small\n");
        return false;
    }

    var rp: c_int = regStart; // read position
    const count = std.mem.readInt(u32, data[@intCast(rp)..][0..4], .little);
    rp += 4;

    if (count == 0) {
        rdr.slots = null;
        rdr.slotCount = 0;
        // Wraps as the C pointer difference narrowed to int does (see the regEnd note above).
        loadTags(rdr, data + @as(usize, @intCast(rp)), regEnd -% rp);
        return true;
    }

    // Each entry is at least 5 bytes (kind + 4-byte length). A count that cannot fit the remaining
    // registry bytes is a corrupt header, so reject it before allocating.
    if (rp > regEnd or count > @as(usize, @intCast(regEnd - rp)) / 5) {
        _ = c.printf("b3ReplayFile: registry count out of range\n");
        return false;
    }

    const slots: [*c]Slot = @ptrCast(@alignCast(c.b3Alloc(@as(usize, count) * @sizeOf(Slot))));
    @memset(slots[0..count], std.mem.zeroes(Slot));

    for (0..count) |i| {
        if (rp + 5 > regEnd) {
            _ = c.printf("b3ReplayFile: registry truncated at entry %u\n", @as(c_uint, @intCast(i)));
            freeSlots(slots, @intCast(count));
            return false;
        }
        const at: usize = @intCast(rp);
        const kind = data[at];
        const byteCount = std.mem.readInt(u32, data[at + 1 ..][0..4], .little);
        rp += 5;
        var err: ?[*:0]const u8 = null;
        if (byteCount == 0 or byteCount > std.math.maxInt(i32)) {
            err = "has an invalid byte count";
        } else if (byteCount > @as(usize, @intCast(regEnd - rp))) {
            err = "bytes out of bounds";
        } else {
            const bytes: [*]u8 = @ptrCast(c.b3Alloc(byteCount).?);
            @memcpy(bytes[0..byteCount], data[@intCast(rp)..][0..byteCount]);
            slots[i].kind = kind;
            slots[i].byteCount = @intCast(byteCount);
            slots[i].bytes = bytes;

            // Validate the compound.
            // todo validate other types?
            if (kind == c.b3_geometryCompound and c.b3ValidateCompound(bytes, @intCast(byteCount)) == null) {
                err = "is not a valid compound";
            }
        }
        if (err) |e| {
            _ = c.printf("b3ReplayFile: registry entry %u %s\n", @as(c_uint, @intCast(i)), e);
            freeSlots(slots, @intCast(count));
            return false;
        }
        rp += @intCast(byteCount);
    }

    rdr.slots = slots;
    rdr.slotCount = @intCast(count);
    loadTags(rdr, data + @as(usize, @intCast(rp)), regEnd - rp);
    return true;
}

/// Walk the op stream once without dispatching: count Step ops and grab the first step's tuning.
fn scanFile(player: *Player) void {
    const data = player.data;
    const size = player.registryEnd;
    var cursor = player.headerEnd;
    var frameCount: c_int = 0;
    var gotStep = false;

    while (cursor + 4 <= size) {
        const at: usize = @intCast(cursor);
        const opcode = data[at];
        const payloadSize = std.mem.readInt(u24, data[at + 1 ..][0..3], .little);
        const payloadStart = cursor + 4;
        if (payloadStart + @as(c_int, payloadSize) > size) break;
        const payload = data[@intCast(payloadStart)..];
        if (opcode == c.b3_recOpStep) {
            frameCount += 1;
            if (!gotStep and payloadSize >= 12) {
                // Step's args are world (u32), dt (f32), subStepCount (i32)
                player.recordedDt = @bitCast(std.mem.readInt(u32, payload[4..8], .little));
                player.recordedSubStepCount = @bitCast(std.mem.readInt(u32, payload[8..12], .little));
                gotStep = true;
            }
        } else if (opcode == c.b3_recOpRecordingBounds and payloadSize >= @sizeOf(c.b3AABB)) {
            // Payload is a single b3AABB (lower xyz, upper xyz as f32), written at stop so the
            // viewer can frame the whole recorded motion without playing to the end.
            @memcpy(std.mem.asBytes(&player.bounds), payload[0..@sizeOf(c.b3AABB)]);
        }
        cursor = payloadStart + @as(c_int, payloadSize);
    }
    player.frameCount = frameCount;
}

/// Free one keyframe's heap.
fn freeKeyframe(kf: *c.b3RecKeyframe) void {
    if (kf.image != null) c.b3Free(kf.image, @intCast(kf.imageCapacity));
    if (kf.bodyIds != null) c.b3Free(kf.bodyIds, @as(usize, @intCast(kf.bodyIdCount)) * @sizeOf(c.b3BodyId));
}

/// Pre-populate keyframeRec's registry to mirror rdr.slots so geometry ids stay stable during
/// b3SerializeWorld. Each slot becomes one entry with id == slot index, even byte-identical slots that
/// a hash collision left undeduplicated in an already-recorded file. b3SerializeWorld then resolves a
/// live blob back to a valid slot index via the registry's exact dedup, so capture never grows it.
fn seedKeyframeRegistry(player: *Player) void {
    const reg = &player.keyframeRec.*.registry;
    for (0..@intCast(player.rdr.slotCount)) |i| {
        const slot = elem(player.rdr.slots, i);
        const h = c.b3Hash64NonZero(slot.bytes, slot.byteCount);
        const id = c.b3AppendGeometry(reg, slot.kind, h, slot.bytes, slot.byteCount);
        // Seeding in order without dedup keeps id == slot index.
        base.assert(id == i);
    }
}

/// Capture a restore-point keyframe for the just-completed frame. rdr.cursor already points to
/// the next frame's Step op.
fn captureKeyframe(player: *Player) void {
    const world = c.b3GetWorldFromId(player.rdr.replayWorldId);
    var buf = std.mem.zeroes(c.b3RecBuffer);

    const regCountBefore = player.keyframeRec.*.registry.entries.count;

    _ = c.b3SerializeWorld(world, &buf, player.keyframeRec);
    // Registry must not grow: all geometry was pre-seeded and the registry dedups exactly.
    base.assert(player.keyframeRec.*.registry.entries.count == regCountBefore);

    const bodyBytes = @as(usize, @intCast(player.bodyIdCount)) * @sizeOf(c.b3BodyId);
    const newBytes = @as(usize, @intCast(buf.capacity)) + bodyBytes;

    // Make room under the budget by doubling the spacing and evicting off-grid keyframes.
    while (player.keyframeCount > 0 and player.keyframeBytes + newBytes > player.keyframeBudget) {
        player.keyframeInterval *= 2;
        var kept: c_int = 0;
        var keptBytes: usize = 0;
        for (0..@intCast(player.keyframeCount)) |i| {
            const kf = elem(player.keyframes, i);
            if (@rem(kf.frame, player.keyframeInterval) == 0) {
                player.keyframes[@intCast(kept)] = kf.*;
                keptBytes += @as(usize, @intCast(kf.imageCapacity)) + @as(usize, @intCast(kf.bodyIdCount)) * @sizeOf(c.b3BodyId);
                kept += 1;
            } else {
                freeKeyframe(kf);
            }
        }
        const progress = kept < player.keyframeCount;
        player.keyframeCount = kept;
        player.keyframeBytes = keptBytes;
        if (!progress) break;
    }

    // Grow the keyframe ring if needed.
    if (player.keyframeCount >= player.keyframeCapacity) {
        const newCap: c_int = if (player.keyframeCapacity < 8) 8 else player.keyframeCapacity * 2;
        const kfSize: c_int = @sizeOf(c.b3RecKeyframe);
        player.keyframes = @ptrCast(@alignCast(c.b3GrowAlloc(player.keyframes, player.keyframeCapacity * kfSize, newCap * kfSize)));
        player.keyframeCapacity = newCap;
    }

    const kf = elem(player.keyframes, player.keyframeCount);
    kf.image = buf.data;
    kf.imageSize = buf.size;
    kf.imageCapacity = buf.capacity;
    kf.frame = player.frame;
    kf.cursor = player.rdr.cursor;
    kf.divergeFrame = player.divergeFrame;
    kf.diverged = player.rdr.diverged;
    kf.bodyIdCount = player.bodyIdCount;
    kf.bodyIds = null;
    if (bodyBytes > 0) {
        kf.bodyIds = @ptrCast(@alignCast(c.b3Alloc(bodyBytes)));
        @memcpy(kf.bodyIds[0..@intCast(player.bodyIdCount)], player.bodyIds[0..@intCast(player.bodyIdCount)]);
    }

    player.keyframeBytes += newBytes;
    player.keyframeCount += 1;
    player.lastKeyframeFrame = player.frame;
}

/// Restore the outliner list verbatim so ordinals match the restored frame.
fn restoreBodyIds(player: *Player, ids: [*c]const c.b3BodyId, count: c_int) void {
    grow(&player.bodyIds, &player.bodyIdCap, count, 0);
    player.bodyIdCount = count;
    if (count > 0) @memcpy(player.bodyIds[0..@intCast(count)], ids[0..@intCast(count)]);
}

/// Restore the world in-place from a keyframe image.
fn restoreKeyframe(player: *Player, kf: *const c.b3RecKeyframe) void {
    const world = c.b3GetWorldFromId(player.rdr.replayWorldId);
    if (c.b3DeserializeIntoShell(kf.image, kf.imageSize, world, &player.rdr) == false) {
        player.rdr.ok = false;
        return;
    }
    player.rdr.cursor = kf.cursor;
    player.rdr.ok = true;
    player.rdr.diverged = kf.diverged;
    player.frame = kf.frame;
    player.divergeFrame = kf.divergeFrame;
    player.atEnd = false;
    player.atPreStep = false;

    restoreBodyIds(player, kf.bodyIds, kf.bodyIdCount);
}

/// Create a replay world carrying the host debug-shape callbacks. Every world the player
/// stands up funnels through here so the sample renderer can draw replayed shapes.
fn createWorld(player: *const Player) c.b3WorldId {
    var worldDef = c.b3DefaultWorldDef();
    worldDef.createDebugShape = player.createDebugShape;
    worldDef.destroyDebugShape = player.destroyDebugShape;
    worldDef.userDebugShapeContext = player.debugShapeContext;
    // Carry the requested worker count so a rebuild on Restart or backward seek keeps the same
    // graph partitioning. Replaying at a different count than recorded is a determinism check.
    worldDef.workerCount = @intCast(c.b3MaxInt(1, player.recordedWorkerCount));
    return c.b3CreateWorld(&worldDef);
}

pub export fn b3CreatePlayer(data: ?*const anyopaque, size: c_int, workerCount: c_int) ?*Player {
    if (data == null or size < @sizeOf(c.b3RecHeader)) {
        _ = c.printf("b3RecPlayer_Create: recording too small\n");
        return null;
    }
    const bytes: [*]const u8 = @ptrCast(data.?);

    var hdr: c.b3RecHeader = undefined;
    @memcpy(std.mem.asBytes(&hdr), bytes[0..@sizeOf(c.b3RecHeader)]);

    if (hdr.magic != c.B3_REC_MAGIC) {
        _ = c.printf("b3RecPlayer_Create: bad magic 0x%08X\n", @as(c_uint, hdr.magic));
        return null;
    }
    // Only the major version is breaking. Minor bumps are additive op-stream changes that keep the
    // header shape, and the dispatcher skips opcodes it doesn't know, so a minor mismatch still loads.
    if (hdr.versionMajor != c.B3_REC_VERSION_MAJOR) {
        _ = c.printf("b3RecPlayer_Create: version mismatch %u.%u vs %u.%u\n", @as(c_uint, hdr.versionMajor), @as(c_uint, hdr.versionMinor), @as(c_uint, c.B3_REC_VERSION_MAJOR), @as(c_uint, c.B3_REC_VERSION_MINOR));
        return null;
    }
    if (hdr.pointerWidth != @sizeOf(*anyopaque)) {
        _ = c.printf("b3RecPlayer_Create: pointer width mismatch %u vs %u\n", @as(c_uint, hdr.pointerWidth), @as(c_uint, @sizeOf(*anyopaque)));
        return null;
    }
    if (hdr.bigEndian != 0) {
        _ = c.printf("b3RecPlayer_Create: big-endian recording not supported\n");
        return null;
    }

    // Every recording is snapshot-seeded: the seed blob sits between the header and the op stream.
    if (hdr.snapshotSize == 0) {
        _ = c.printf("b3RecPlayer_Create: missing snapshot seed\n");
        return null;
    }

    // snapshotSize and registryOffset are 64-bit and come from the file. Validate in 64-bit so a
    // hostile value can't wrap when narrowed to int, then narrow once the bounds are known good.
    const headerEnd64 = @as(u64, @sizeOf(c.b3RecHeader)) +% hdr.snapshotSize;
    const registryEnd64: u64 = if (hdr.registryOffset != 0) hdr.registryOffset else @intCast(size);

    if (headerEnd64 < @sizeOf(c.b3RecHeader) or headerEnd64 > registryEnd64 or registryEnd64 > @as(u64, @intCast(size))) {
        _ = c.printf("b3RecPlayer_Create: corrupt offsets\n");
        return null;
    }

    const headerEnd: c_int = @intCast(headerEnd64);
    const registryEnd: c_int = @intCast(registryEnd64);

    // Own a private copy so the caller can free their buffer right away.
    const n: usize = @intCast(size);
    const copy: [*]u8 = @ptrCast(c.b3Alloc(n).?);
    @memcpy(copy[0..n], bytes[0..n]);

    const player: *Player = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(Player)).?));
    player.* = std.mem.zeroes(Player);

    player.data = copy;
    player.size = size;
    player.headerEnd = headerEnd;
    player.registryEnd = registryEnd;
    player.lengthScale = hdr.lengthScale;
    player.previousLengthScale = c.b3GetLengthUnitsPerMeter();
    player.frame = 0;
    player.frameCount = 0;
    player.recordedDt = 0.0;
    player.recordedSubStepCount = 0;
    player.recordedWorkerCount = workerCount;
    player.atEnd = false;
    player.atPreStep = false;
    player.divergeFrame = -1;
    player.keyframeMinInterval = keyframe_interval_default;
    player.keyframeInterval = keyframe_interval_default;
    player.keyframeBudget = keyframe_budget_default;
    player.lastKeyframeFrame = 0;

    // Set length scale so replay reproduces the same tuning constants.
    if (hdr.lengthScale > 0.0) c.b3SetLengthUnitsPerMeter(hdr.lengthScale);

    // Count frames and read first step's dt so the viewer can show hz up front.
    scanFile(player);

    // Create the replay world. Debug-shape callbacks are NULL here; the sample wires
    // them right after Create via b3RecPlayer_SetDebugShapeCallbacks, which rebuilds.
    const worldId = createWorld(player);

    // Initialize the reader.
    player.rdr.data = copy;
    player.rdr.size = size;
    player.rdr.cursor = headerEnd;
    player.rdr.replayWorldId = worldId;
    player.rdr.ok = true;
    player.rdr.diverged = false;
    player.rdr.owner = player;

    // Load the trailing geometry registry.
    if (!loadSlots(&player.rdr, copy, size, hdr.registryOffset, hdr.registryByteCount)) {
        c.b3DestroyWorld(worldId);
        c.b3Free(copy, n);
        c.b3Free(player, @sizeOf(Player));
        return null;
    }

    // Restore the seed snapshot to stand up the replay world. The blob doubles as the frame-0
    // restore image, owned by the copy held above.
    const snapStart = @sizeOf(c.b3RecHeader);
    const snapSize: c_int = @intCast(hdr.snapshotSize);
    const replayWorld = c.b3GetWorldFromId(worldId);
    if (c.b3DeserializeIntoShell(copy + snapStart, snapSize, replayWorld, &player.rdr) == false) {
        _ = c.printf("b3RecPlayer_Create: snapshot deserialization failed\n");
        c.b3DestroyWorld(worldId);
        freeSlots(player.rdr.slots, player.rdr.slotCount);
        freeTags(&player.rdr);
        c.b3Free(copy, n);
        c.b3Free(player, @sizeOf(Player));
        return null;
    }
    player.rdr.cursor = headerEnd;
    player.frame0Image = copy + snapStart;
    player.frame0Size = snapSize;

    // Seed the outliner from the restored world (snapshot bodies bypass the create hook) and save
    // the frame-0 restore copy.
    seedFrame0BodyIds(player);

    // Build the keyframe recording with a pre-seeded registry that mirrors rdr.slots,
    // so b3SerializeWorld geometry ids stay stable across captures.
    player.keyframeRec = c.b3CreateRecording(0);
    seedKeyframeRegistry(player);

    return player;
}

pub export fn b3DestroyPlayer(player: ?*Player) void {
    const p = player orelse return;

    if (c.b3World_IsValid(p.rdr.replayWorldId)) c.b3DestroyWorld(p.rdr.replayWorldId);

    // Free shape data.
    freeSlots(p.rdr.slots, p.rdr.slotCount);

    // Free reader scratch.
    if (p.rdr.matScratch != null) c.b3Free(p.rdr.matScratch, @as(usize, @intCast(p.rdr.matScratchCap)) * @sizeOf(c.b3SurfaceMaterial));
    if (p.rdr.proxyScratch != null) c.b3Free(p.rdr.proxyScratch, @as(usize, @intCast(p.rdr.proxyScratchCap)) * @sizeOf(c.b3Vec3));
    if (p.rdr.hits != null) c.b3Free(p.rdr.hits, @as(usize, @intCast(p.rdr.hitCap)) * @sizeOf(Hit));
    freeTags(&p.rdr);

    // Free the per-frame query store.
    if (p.frameQueries != null) c.b3Free(p.frameQueries, @as(usize, @intCast(p.frameQueryCap)) * @sizeOf(DrawQuery));
    if (p.frameHits != null) c.b3Free(p.frameHits, @as(usize, @intCast(p.frameHitCap)) * @sizeOf(Hit));

    // Free keyframe ring.
    for (0..@intCast(p.keyframeCount)) |i| freeKeyframe(elem(p.keyframes, i));
    if (p.keyframes != null) c.b3Free(p.keyframes, @as(usize, @intCast(p.keyframeCapacity)) * @sizeOf(c.b3RecKeyframe));

    // The keyframe recording owns only its buffer and registry; b3DestroyRecording frees both.
    if (p.keyframeRec != null) c.b3DestroyRecording(p.keyframeRec);

    // Free the outliner body lists.
    if (p.bodyIds != null) c.b3Free(p.bodyIds, @as(usize, @intCast(p.bodyIdCap)) * @sizeOf(c.b3BodyId));
    if (p.frame0BodyIds != null) c.b3Free(p.frame0BodyIds, @as(usize, @intCast(p.frame0BodyIdCount)) * @sizeOf(c.b3BodyId));

    // frame0Image points into the owned data copy, not separately allocated.

    c.b3Free(p.data, @intCast(p.size));

    // Restore the global length scale.
    c.b3SetLengthUnitsPerMeter(p.previousLengthScale);

    c.b3Free(p, @sizeOf(Player));
}

/// Capture a keyframe at a frame boundary when the frame lands on the keyframe grid.
fn keyframeAtBoundary(player: *Player) void {
    if (player.frame > player.lastKeyframeFrame and @rem(player.frame, player.keyframeInterval) == 0) {
        captureKeyframe(player);
    }
}

/// Latch the first frame whose state hash diverged. The hash belongs to the frame Step just
/// advanced, so latch against the current frame, not the next Step which would be one late.
fn latchDivergence(player: *Player) void {
    if (player.divergeFrame < 0 and player.rdr.diverged) player.divergeFrame = player.frame;
}

pub export fn b3RecPlayer_StepFrame(player: *Player) bool {
    // This is never true when full stepping
    player.atPreStep = false;

    if (player.atEnd) return false;

    // Reset the per-frame query store before this frame's records are dispatched.
    player.frameQueryCount = 0;
    player.frameHitCount = 0;

    // A frame is its leading inputs (queries and between-step mutators), one Step, and the Step's
    // trailing StateHash. Queries are recorded before the Step they belong to, so they stash here
    // against the world state they were computed for.
    var stepped = false;
    while (true) {
        if (player.rdr.cursor >= player.registryEnd or !player.rdr.ok) {
            player.atEnd = true;
            return stepped;
        }

        // Once stepped, the StateHash is the only record still belonging to this frame. Anything else
        // begins the next frame, so stop and let the next StepFrame consume it. Capture a keyframe at
        // the boundary.
        if (stepped and player.rdr.data[@intCast(player.rdr.cursor)] != c.b3_recOpStateHash) {
            keyframeAtBoundary(player);
            return true;
        }

        const op = dispatchOne(&player.rdr);
        if (op < 0 or op == c.b3_recOpDestroyWorld) { // stream exhausted, or end of recording
            player.atEnd = true;
            return stepped;
        }
        if (op == c.b3_recOpStep) {
            player.frame += 1;
            stepped = true;
        } else if (op == c.b3_recOpStateHash) { // trailing record of the frame just stepped
            latchDivergence(player);
        }
    }
}

pub export fn b3RecPlayer_SubStepFrame(player: *Player) void {
    if (player.atEnd) return;

    // Reset the per-frame query store before this frame's records are dispatched.
    if (player.atPreStep == false) {
        player.frameQueryCount = 0;
        player.frameHitCount = 0;
    }

    // A frame is its leading inputs (queries and between-step mutators), one Step, and the Step's
    // trailing StateHash. Queries are recorded before the Step they belong to, so they stash here
    // against the world state they were computed for.
    var stepped = false;
    var haveCreateBodyOp = false;
    while (true) {
        if (player.rdr.cursor >= player.registryEnd or !player.rdr.ok) {
            player.atEnd = true;
            player.atPreStep = false;
            return;
        }

        // Once stepped, the StateHash is the only record still belonging to this frame. Anything else
        // begins the next frame, so stop and let the next StepFrame consume it. Capture a keyframe at
        // the boundary.
        const currentOpCode = player.rdr.data[@intCast(player.rdr.cursor)];
        if (stepped and currentOpCode != c.b3_recOpStateHash) {
            keyframeAtBoundary(player);
            return;
        }

        if (player.atPreStep == false and haveCreateBodyOp == true and currentOpCode == c.b3_recOpStep) {
            player.atPreStep = true;
            return;
        }

        const op = dispatchOne(&player.rdr);
        if (op < 0 or op == c.b3_recOpDestroyWorld) { // stream exhausted, or end of recording
            player.atEnd = true;
            player.atPreStep = false;
            return;
        }

        if (op == c.b3_recOpCreateBody) {
            base.assert(player.atPreStep == false);
            haveCreateBodyOp = true;
        }

        if (op == c.b3_recOpStep) {
            player.atPreStep = false;
            player.frame += 1;
            stepped = true;
        } else if (op == c.b3_recOpStateHash) { // trailing record of the frame just stepped
            latchDivergence(player);
        }
    }
}

pub export fn b3RecPlayer_Restart(player: *Player) void {
    // Restore the frame-0 image in place so the replay world id stays stable across a restart or
    // backward scrub. Stepping resumes at the first Step, which rebuilds the body list deterministically.
    const world = c.b3GetWorldFromId(player.rdr.replayWorldId);
    if (c.b3DeserializeIntoShell(player.frame0Image, player.frame0Size, world, &player.rdr) == false) {
        player.rdr.ok = false;
        return;
    }
    player.rdr.cursor = player.headerEnd;
    player.rdr.ok = true;
    player.rdr.diverged = false;
    player.frame = 0;
    player.divergeFrame = -1;
    player.atEnd = false;
    player.atPreStep = false;

    // Frame 0 is the pre-step snapshot with no recorded queries, so clear the per-frame store. This
    // keeps the last stepped frame's queries from lingering on a restart or a backward scrub to 0.
    player.frameQueryCount = 0;
    player.frameHitCount = 0;

    // Roll the outliner body list back to its frame-0 contents.
    restoreBodyIds(player, player.frame0BodyIds, player.frame0BodyIdCount);
}

pub export fn b3RecPlayer_SeekFrame(player: ?*Player, targetFrame: c_int) void {
    const p = player orelse return;

    p.atPreStep = false;

    const target = @max(targetFrame, 0);

    // Find the best keyframe strictly before the target.
    var best: ?*const c.b3RecKeyframe = null;
    for (0..@intCast(p.keyframeCount)) |i| {
        const kf = elem(p.keyframes, i);
        if (kf.frame < target and (best == null or kf.frame > best.?.frame)) best = kf;
    }

    if (target < p.frame) {
        // Backward seek: restore keyframe or restart from frame 0.
        if (best) |kf| restoreKeyframe(p, kf) else b3RecPlayer_Restart(p);
    } else if (best != null and best.?.frame > p.frame) {
        // Forward seek that can skip ahead via a keyframe.
        restoreKeyframe(p, best.?);
    }

    while (p.frame < target and b3RecPlayer_StepFrame(p)) {}
}

pub export fn b3RecPlayer_GetWorldId(player: ?*const Player) c.b3WorldId {
    // Not `return if (player) |p| ... else c.b3_nullWorldId`: Zig 0.17 on aarch64, in every
    // release mode, returns garbage for that shape when the result is a 4-byte extern struct
    // (C saw {0,0} for a live world; Debug and Zig 0.16 are right). The orelse form is right.
    const p = player orelse return c.b3_nullWorldId;
    return p.rdr.replayWorldId;
}

pub export fn b3RecPlayer_GetFrame(player: ?*const Player) c_int {
    return if (player) |p| p.frame else 0;
}

pub export fn b3RecPlayer_GetFrameCount(player: ?*const Player) c_int {
    return if (player) |p| p.frameCount else 0;
}

pub export fn b3RecPlayer_IsAtEnd(player: ?*const Player) bool {
    return if (player) |p| p.atEnd else true;
}

pub export fn b3RecPlayer_IsAtPreStep(player: ?*const Player) bool {
    return if (player) |p| p.atPreStep else false;
}

pub export fn b3RecPlayer_HasDiverged(player: ?*const Player) bool {
    return if (player) |p| p.rdr.diverged else false;
}

pub export fn b3RecPlayer_GetInfo(player: ?*const Player) c.b3RecPlayerInfo {
    var info = std.mem.zeroes(c.b3RecPlayerInfo);
    if (player) |p| {
        info.frameCount = p.frameCount;
        info.workerCount = p.recordedWorkerCount;
        info.timeStep = p.recordedDt;
        info.subStepCount = p.recordedSubStepCount;
        info.lengthScale = p.lengthScale;
        info.bounds = p.bounds;
    }
    return info;
}

pub export fn b3RecPlayer_GetDivergeFrame(player: ?*const Player) c_int {
    return if (player) |p| p.divergeFrame else -1;
}

pub export fn b3RecPlayer_SetWorkerCount(player: ?*Player, count: c_int) void {
    const p = player orelse return;

    p.recordedWorkerCount = c.b3ClampInt(count, 1, c.B3_MAX_WORKERS);

    // Apply to the live world now so the next steps re-partition without a rebuild. Worker count is
    // host state, not part of a keyframe image, so it survives an in-place restore. A rebuild on
    // Restart or deep backward seek picks the count back up through createWorld.
    if (c.b3World_IsValid(p.rdr.replayWorldId)) c.b3World_SetWorkerCount(p.rdr.replayWorldId, p.recordedWorkerCount);
}

pub export fn b3RecPlayer_SetKeyframePolicy(player: ?*Player, budgetBytes: usize, minIntervalFrames: c_int) void {
    const p = player orelse return;
    if (budgetBytes > 0) p.keyframeBudget = budgetBytes;
    if (minIntervalFrames > 0) p.keyframeMinInterval = minIntervalFrames;

    // Drop the ring so it repopulates under the new policy on the next replay.
    for (0..@intCast(p.keyframeCount)) |i| freeKeyframe(elem(p.keyframes, i));
    p.keyframeCount = 0;
    p.keyframeBytes = 0;
    p.keyframeInterval = p.keyframeMinInterval;
    p.lastKeyframeFrame = 0;
}

pub export fn b3RecPlayer_GetKeyframeBudget(player: ?*const Player) usize {
    return if (player) |p| p.keyframeBudget else 0;
}

pub export fn b3RecPlayer_GetKeyframeMinInterval(player: ?*const Player) c_int {
    return if (player) |p| p.keyframeMinInterval else 0;
}

pub export fn b3RecPlayer_GetKeyframeInterval(player: ?*const Player) c_int {
    return if (player) |p| p.keyframeInterval else 0;
}

pub export fn b3RecPlayer_GetKeyframeBytes(player: ?*const Player) usize {
    return if (player) |p| p.keyframeBytes else 0;
}

pub export fn b3RecPlayer_GetBodyCount(player: ?*const Player) c_int {
    return if (player) |p| p.bodyIdCount else 0;
}

pub export fn b3RecPlayer_GetBodyId(player: ?*const Player, index: c_int) c.b3BodyId {
    const p = player orelse return c.b3_nullBodyId;
    if (index < 0 or index >= p.bodyIdCount) return c.b3_nullBodyId;
    return p.bodyIds[@intCast(index)];
}

/// A selected query draws in one reserved color so it stands out when every query is drawn at once.
fn selColor(selected: bool, color: c.b3HexColor) c.b3HexColor {
    return if (selected) c.b3_colorPlum else color;
}

/// The frame hits of one draw record.
fn queryHits(player: *const Player, q: *const DrawQuery) []const Hit {
    if (q.hitCount == 0) return &.{}; // frameHits stays null until a query stores a hit
    const start: usize = @intCast(q.hitStart);
    return player.frameHits[start .. start + @as(usize, @intCast(q.hitCount))];
}

/// Highlight each reported overlap shape by its AABB. Skip any destroyed since the query, per the
/// b3Shape_GetAABB contract that overlap results may contain stale shapes.
fn drawHitBounds(player: *const Player, q: *const DrawQuery, draw: *c.b3DebugDraw, color: c.b3HexColor) void {
    const drawBounds = draw.DrawBoundsFcn orelse return;
    for (queryHits(player, q)) |h| {
        if (c.b3Shape_IsValid(h.id) == false) continue;
        drawBounds(c.b3Shape_GetAABB(h.id), color, draw.context);
    }
}

/// Draw a recorded shape proxy at basePos. A lone point with no radius draws a fat point, a lone point
/// with a radius draws a translucent sphere, and a multi-point cloud draws its points. Capsule and hull
/// proxies are rare and fall through to the point cloud for now.
fn drawProxy(draw: *c.b3DebugDraw, basePos: c.b3Pos, q: *const DrawQuery, color: c.b3HexColor) void {
    if (q.proxyCount == 1) {
        const p = c.b3OffsetPos(basePos, q.proxyPoints[0]);
        if (q.proxyRadius > 0.0) {
            if (draw.DrawSphereFcn) |f| f(p, q.proxyRadius, color, 0.5, draw.context);
        } else if (draw.DrawPointFcn) |f| {
            f(p, 10.0, color, draw.context);
        }
    } else if (q.proxyCount == 2 and q.proxyRadius > 0.0) {
        if (draw.DrawCapsuleFcn) |f| {
            const p1 = c.b3OffsetPos(basePos, q.proxyPoints[0]);
            const p2 = c.b3OffsetPos(basePos, q.proxyPoints[1]);
            f(p1, p2, q.proxyRadius, color, 0.5, draw.context);
        }
    } else if (q.proxyCount >= 2 and draw.DrawPointFcn != null) {
        for (q.proxyPoints[0..@intCast(q.proxyCount)]) |point| {
            draw.DrawPointFcn.?(c.b3OffsetPos(basePos, point), 6.0, color, draw.context);
        }
    }
}

/// A cast's hit points and their normals.
fn drawCastHits(player: *const Player, q: *const DrawQuery, draw: *c.b3DebugDraw, pointColor: c.b3HexColor, normalColor: c.b3HexColor) void {
    for (queryHits(player, q)) |h| {
        if (draw.DrawPointFcn) |f| f(h.point, 4.0, pointColor, draw.context);
        if (draw.DrawSegmentFcn) |f| f(h.point, c.b3OffsetPos(h.point, c.b3MulSV(0.2, h.normal)), normalColor, draw.context);
    }
}

pub export fn b3RecPlayer_DrawFrameQueries(player: ?*Player, debugDraw: ?*c.b3DebugDraw, queryIndex: c_int, selectedIndex: c_int) void {
    const p = player orelse return;
    const draw = debugDraw orelse return;

    // queryIndex < 0 draws every query, otherwise just the one selected in the viewer. The query at
    // selectedIndex draws in one reserved color and is labeled, so it stands out among the rest.
    var qi: c_int = 0;
    while (qi < p.frameQueryCount) : (qi += 1) {
        if (queryIndex >= 0 and qi != queryIndex) continue;

        const q = elem(p.frameQueries, qi);
        const selected = qi == selectedIndex;

        switch (q.kind) {
            c.B3_RECQ_CAST_RAY, c.B3_RECQ_CAST_RAY_CLOSEST => {
                const origin = q.origin;
                const end = c.b3OffsetPos(origin, q.translation);
                if (draw.DrawSegmentFcn) |f| f(origin, end, selColor(selected, c.b3_colorYellow), draw.context);
                drawCastHits(p, q, draw, selColor(selected, c.b3_colorYellow), selColor(selected, c.b3_colorYellowGreen));
            },
            c.B3_RECQ_CAST_SHAPE => {
                // Draw the cast line and the proxy at its start, then each hit point and normal.
                if (draw.DrawSegmentFcn) |f| f(q.origin, c.b3OffsetPos(q.origin, q.translation), selColor(selected, c.b3_colorSkyBlue), draw.context);
                drawProxy(draw, q.origin, q, selColor(selected, c.b3_colorLightGreen));
                for (queryHits(p, q)) |h| {
                    if (draw.DrawPointFcn) |f| f(h.point, 4.0, selColor(selected, c.b3_colorSkyBlue), draw.context);
                    if (draw.DrawSegmentFcn) |f| f(h.point, c.b3OffsetPos(h.point, c.b3MulSV(0.2, h.normal)), selColor(selected, c.b3_colorLightSkyBlue), draw.context);
                    if (draw.DrawSphereFcn != null) {
                        const at = c.b3OffsetPos(q.origin, c.b3MulSV(h.fraction, q.translation));
                        drawProxy(draw, at, q, selColor(selected, c.b3_colorSkyBlue));
                    }
                }
            },
            c.B3_RECQ_CAST_MOVER => {
                var c1 = c.b3OffsetPos(q.origin, q.mover.center1);
                var c2 = c.b3OffsetPos(q.origin, q.mover.center2);
                const color: c.b3HexColor = c.b3_colorLightSkyBlue;
                if (draw.DrawCapsuleFcn) |f| {
                    f(c1, c2, q.mover.radius, selColor(selected, color), 0.6, draw.context);

                    if (q.castFraction > 0.01) {
                        const d = c.b3MulSV(q.castFraction, q.translation);
                        c1 = c.b3OffsetPos(c1, d);
                        c2 = c.b3OffsetPos(c2, d);
                        f(c1, c2, q.mover.radius, color, 0.3, draw.context);
                    }
                }
            },
            c.B3_RECQ_COLLIDE_MOVER => {
                const c1 = c.b3OffsetPos(q.origin, q.mover.center1);
                const c2 = c.b3OffsetPos(q.origin, q.mover.center2);
                const color: c.b3HexColor = c.b3_colorTan;
                if (draw.DrawCapsuleFcn) |f| f(c1, c2, q.mover.radius, selColor(selected, color), 0.6, draw.context);

                for (queryHits(p, q)) |h| {
                    const point = c.b3OffsetPos(q.origin, h.plane.point);
                    if (draw.DrawSegmentFcn) |f| f(point, c.b3OffsetPos(point, c.b3MulSV(0.2, h.plane.plane.normal)), selColor(selected, c.b3_colorOrange), draw.context);
                }
            },
            c.B3_RECQ_OVERLAP_AABB => {
                if (draw.DrawBoundsFcn) |f| f(q.aabb, selColor(selected, c.b3_colorLimeGreen), draw.context);
                drawHitBounds(p, q, draw, selColor(selected, c.b3_colorMagenta));
            },
            c.B3_RECQ_OVERLAP_SHAPE => {
                // The overlap proxy sits at the origin; draw it, then the overlapping shape bounds.
                drawProxy(draw, q.origin, q, selColor(selected, c.b3_colorLimeGreen));
                drawHitBounds(p, q, draw, selColor(selected, c.b3_colorMagenta));
            },
            else => {},
        }

        // Label the selected query at its origin so it reads by name among the others. The overlap AABB
        // has no origin, so anchor at the box center. Untagged queries (no key) rely on the color alone.
        if (selected and q.key != 0 and draw.DrawStringFcn != null) {
            var name: [*c]const u8 = null;
            var id: u64 = 0;
            if (findTag(&p.rdr, q.key)) |tag| {
                name = &tag.queryName;
                id = tag.id;
            }
            var label: [64]u8 = undefined;
            if (name != null and name[0] != 0 and id != 0) {
                _ = c.snprintf(&label, label.len, "%.40s (%llu)", name, @as(c_ulonglong, id));
            } else if (name != null and name[0] != 0) {
                _ = c.snprintf(&label, label.len, "%.40s", name);
            } else {
                _ = c.snprintf(&label, label.len, "#%llu", @as(c_ulonglong, id));
            }
            var labelPos = q.origin;
            if (q.kind == c.B3_RECQ_OVERLAP_AABB) {
                labelPos = c.b3ToPos(c.b3AABB_Center(q.aabb));
            } else if (q.kind == c.B3_RECQ_CAST_MOVER or q.kind == c.B3_RECQ_COLLIDE_MOVER) {
                // Sit the label just past the center2 end cap, which for an upright mover is above it.
                const c1 = c.b3OffsetPos(q.origin, q.mover.center1);
                const c2 = c.b3OffsetPos(q.origin, q.mover.center2);
                const dir = c.b3Normalize(c.b3SubPos(c2, c1));
                labelPos = c.b3OffsetPos(c2, c.b3MulSV(1.25 * q.mover.radius, dir));
            }
            draw.DrawStringFcn.?(labelPos, &label, c.b3_colorWhite, draw.context);
        }
    }
}

// The internal b3RecQueryKind values match the public b3RecQueryType, so the kind copies across as a
// plain cast. Pin the first and last kinds to catch enum drift.
comptime {
    if (c.b3_recQueryOverlapAABB != 0 or c.B3_RECQ_OVERLAP_AABB != 0) @compileError("query type enum drift");
    if (c.b3_recQueryCollideMover != 6 or c.B3_RECQ_COLLIDE_MOVER != 6) @compileError("query type enum drift");
}

pub export fn b3RecPlayer_GetFrameQueryCount(player: ?*const Player) c_int {
    return if (player) |p| p.frameQueryCount else 0;
}

pub export fn b3RecPlayer_GetFrameQuery(player: ?*const Player, index: c_int) c.b3RecQueryInfo {
    var info = std.mem.zeroes(c.b3RecQueryInfo);
    const p = player orelse return info;
    if (index < 0 or index >= p.frameQueryCount) return info;

    const q = elem(p.frameQueries, index);
    info.type = @bitCast(q.kind);
    info.filter = q.filter;
    info.aabb = q.aabb;
    info.origin = q.origin;
    info.translation = q.translation;
    info.hitCount = q.hitCount;
    info.key = q.key;
    info.id = 0;
    info.name = null;
    if (q.key != 0) {
        if (findTag(&p.rdr, q.key)) |tag| {
            info.id = tag.id;
            // An id-only tag interns an empty name; report it as none so the viewer shows the id alone.
            info.name = if (tag.queryName[0] != 0) &tag.queryName else null;
        }
    }
    return info;
}

pub export fn b3RecPlayer_GetFrameQueryHit(player: ?*const Player, queryIndex: c_int, hitIndex: c_int) c.b3RecQueryHit {
    var hit = std.mem.zeroes(c.b3RecQueryHit);
    const p = player orelse return hit;
    if (queryIndex < 0 or queryIndex >= p.frameQueryCount) return hit;

    const q = elem(p.frameQueries, queryIndex);
    if (hitIndex < 0 or hitIndex >= q.hitCount) return hit;

    const h = elem(p.frameHits, q.hitStart + hitIndex);
    hit.shape = h.id;
    hit.point = h.point;
    hit.normal = h.normal;
    hit.fraction = h.fraction;
    return hit;
}

pub export fn b3RecPlayer_SetDebugShapeCallbacks(player: ?*Player, createDebugShape: ?*const c.b3CreateDebugShapeCallback, destroyDebugShape: ?*const c.b3DestroyDebugShapeCallback, context: ?*anyopaque) void {
    const p = player orelse return;

    p.createDebugShape = createDebugShape;
    p.destroyDebugShape = destroyDebugShape;
    p.debugShapeContext = context;

    // A world fixes its debug-shape callbacks at creation, so rebuild frame 0 under the new
    // wiring. The old world held no adapter shapes (its callbacks were NULL), so the tear-down
    // is balanced. Geometry slots are byte blobs reused as-is, the same path Restart relies on.
    if (c.b3World_IsValid(p.rdr.replayWorldId)) c.b3DestroyWorld(p.rdr.replayWorldId);
    p.rdr.replayWorldId = createWorld(p);
    p.rdr.cursor = p.headerEnd;
    p.rdr.ok = true;
    p.rdr.diverged = false;
    p.frame = 0;
    p.divergeFrame = -1;
    p.atEnd = false;

    // Re-seed the world so its shapes are recreated through the new callbacks.
    const world = c.b3GetWorldFromId(p.rdr.replayWorldId);
    if (c.b3DeserializeIntoShell(p.frame0Image, p.frame0Size, world, &p.rdr) == false) {
        p.rdr.ok = false;
        return;
    }
    p.rdr.cursor = p.headerEnd;

    // Rebuild the outliner from the frame-0 world that was just stood up under the new callbacks.
    seedFrame0BodyIds(p);
}
