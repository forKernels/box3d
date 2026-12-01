//! Port of src/recording.c: the recording byte format (writers, framing, geometry registry,
//! query tags) and the recording lifecycle. The per-op writers b3RecWriteArgs_* / b3RecWrite_* /
//! b3RecWriteRet_* are generated from recording_ops.zig, as the C generated them from the .inl.
//! Every multi-byte value goes on the wire little-endian; the format is pinned by
//! test_recording.c and must stay byte compatible.
const std = @import("std");
const base = @import("base.zig");
const c = base.c;
const array = @import("array.zig");
const ops = @import("recording_ops.zig");
const verstable = @import("verstable.zig");

const Buffer = c.b3RecBuffer;
const Recording = c.b3Recording;

// Buffer helpers

pub export fn b3RecBufAppend(buf: *Buffer, data: ?*const anyopaque, size: c_int) void {
    if (size <= 0) return;

    if (buf.countOnly) {
        buf.size += size;
        return;
    }

    if (buf.size + size > buf.capacity) {
        var newCap = buf.capacity * 2;
        if (newCap < buf.size + size + 64) newCap = buf.size + size + 64;
        if (buf.data == null) {
            buf.data = @ptrCast(c.b3Alloc(@intCast(newCap)));
        } else {
            buf.data = @ptrCast(c.b3GrowAlloc(buf.data, buf.capacity, newCap));
        }
        buf.capacity = newCap;
    }

    const at: usize = @intCast(buf.size);
    const n: usize = @intCast(size);
    @memcpy(buf.data[at .. at + n], @as([*]const u8, @ptrCast(data.?))[0..n]);
    buf.size += size;
}

pub export fn b3RecBufFree(buf: *Buffer) void {
    if (buf.data != null) {
        c.b3Free(buf.data, @intCast(buf.capacity));
        buf.data = null;
        buf.capacity = 0;
        buf.size = 0;
    }
}

// Write primitives

fn putLittle(buf: *Buffer, comptime T: type, v: T) void {
    var b: [@sizeOf(T)]u8 = undefined;
    std.mem.writeInt(T, &b, v, .little);
    b3RecBufAppend(buf, &b, b.len);
}

pub export fn b3RecW_U8(buf: *Buffer, v: u8) void {
    b3RecBufAppend(buf, &v, 1);
}

pub export fn b3RecW_U16(buf: *Buffer, v: u16) void {
    putLittle(buf, u16, v);
}

pub export fn b3RecW_U32(buf: *Buffer, v: u32) void {
    putLittle(buf, u32, v);
}

pub export fn b3RecW_U64(buf: *Buffer, v: u64) void {
    putLittle(buf, u64, v);
}

pub export fn b3RecW_I32(buf: *Buffer, v: i32) void {
    b3RecW_U32(buf, @bitCast(v));
}

pub export fn b3RecW_F32(buf: *Buffer, v: f32) void {
    b3RecW_U32(buf, @bitCast(v));
}

pub export fn b3RecW_F64(buf: *Buffer, v: f64) void {
    b3RecW_U64(buf, @bitCast(v));
}

pub export fn b3RecW_BOOL(buf: *Buffer, v: bool) void {
    b3RecW_U8(buf, @intFromBool(v));
}

pub export fn b3RecW_VEC3(buf: *Buffer, v: c.b3Vec3) void {
    b3RecW_F32(buf, v.x);
    b3RecW_F32(buf, v.y);
    b3RecW_F32(buf, v.z);
}

pub export fn b3RecW_QUAT(buf: *Buffer, v: c.b3Quat) void {
    b3RecW_F32(buf, v.v.x);
    b3RecW_F32(buf, v.v.y);
    b3RecW_F32(buf, v.v.z);
    b3RecW_F32(buf, v.s);
}

pub export fn b3RecW_TRANSFORM(buf: *Buffer, v: c.b3Transform) void {
    b3RecW_VEC3(buf, v.p);
    b3RecW_QUAT(buf, v.q);
}

/// World position at full precision so recordings reproduce the simulation far from the origin:
/// doubles in large-world mode (BOX3D_DOUBLE_PRECISION), else three floats, wire-identical to VEC3.
pub export fn b3RecW_POSITION(buf: *Buffer, v: c.b3Pos) void {
    const write = if (@TypeOf(v.x) == f64) b3RecW_F64 else b3RecW_F32;
    write(buf, v.x);
    write(buf, v.y);
    write(buf, v.z);
}

pub export fn b3RecW_WORLDXF(buf: *Buffer, v: c.b3WorldTransform) void {
    b3RecW_POSITION(buf, v.p);
    b3RecW_QUAT(buf, v.q);
}

pub export fn b3RecW_MATRIX3(buf: *Buffer, v: c.b3Matrix3) void {
    b3RecW_VEC3(buf, v.cx);
    b3RecW_VEC3(buf, v.cy);
    b3RecW_VEC3(buf, v.cz);
}

pub export fn b3RecW_AABB(buf: *Buffer, v: c.b3AABB) void {
    b3RecW_VEC3(buf, v.lowerBound);
    b3RecW_VEC3(buf, v.upperBound);
}

pub export fn b3RecW_QUERYFILTER(buf: *Buffer, v: c.b3QueryFilter) void {
    b3RecW_U64(buf, v.categoryBits);
    b3RecW_U64(buf, v.maskBits);
}

/// Variable length: count, then count points, then radius. The point cloud lives behind a pointer
/// so it cannot ride along as POD.
pub export fn b3RecW_SHAPEPROXY(buf: *Buffer, v: c.b3ShapeProxy) void {
    var count = v.count;
    if (count < 0) count = 0;
    if (count > c.B3_MAX_SHAPE_CAST_POINTS) count = c.B3_MAX_SHAPE_CAST_POINTS;
    b3RecW_I32(buf, count);
    for (0..@intCast(count)) |i| b3RecW_VEC3(buf, v.points[i]);
    b3RecW_F32(buf, v.radius);
}

pub export fn b3RecW_TREESTATS(buf: *Buffer, v: c.b3TreeStats) void {
    b3RecW_I32(buf, v.nodeVisits);
    b3RecW_I32(buf, v.leafVisits);
}

pub export fn b3RecW_RAYRESULT(buf: *Buffer, v: c.b3RayResult) void {
    b3RecW_SHAPEID(buf, v.shapeId);
    b3RecW_POSITION(buf, v.point);
    b3RecW_VEC3(buf, v.normal);
    b3RecW_U64(buf, v.userMaterialId);
    b3RecW_F32(buf, v.fraction);
    b3RecW_I32(buf, v.triangleIndex);
    b3RecW_I32(buf, v.childIndex);
    b3RecW_BOOL(buf, v.hit);
}

pub export fn b3RecW_PLANERESULT(buf: *Buffer, v: c.b3PlaneResult) void {
    b3RecW_VEC3(buf, v.plane.normal);
    b3RecW_F32(buf, v.plane.offset);
    b3RecW_VEC3(buf, v.point);
    b3RecW_I32(buf, v.triangleIndex);
    b3RecW_I32(buf, v.childIndex);
    b3RecW_I32(buf, v.materialIndex);
}

pub export fn b3RecW_WORLDID(buf: *Buffer, v: c.b3WorldId) void {
    b3RecW_U32(buf, c.b3StoreWorldId(v));
}

pub export fn b3RecW_BODYID(buf: *Buffer, v: c.b3BodyId) void {
    b3RecW_U64(buf, c.b3StoreBodyId(v));
}

pub export fn b3RecW_SHAPEID(buf: *Buffer, v: c.b3ShapeId) void {
    b3RecW_U64(buf, c.b3StoreShapeId(v));
}

pub export fn b3RecW_JOINTID(buf: *Buffer, v: c.b3JointId) void {
    b3RecW_U64(buf, c.b3StoreJointId(v));
}

// Pointer-free POD; pointerWidth in the header gates the layout on replay
pub export fn b3RecW_SPHERE(buf: *Buffer, v: c.b3Sphere) void {
    b3RecBufAppend(buf, &v, @sizeOf(c.b3Sphere));
}

pub export fn b3RecW_CAPSULE(buf: *Buffer, v: c.b3Capsule) void {
    b3RecBufAppend(buf, &v, @sizeOf(c.b3Capsule));
}

pub export fn b3RecW_GEOMID(buf: *Buffer, v: u32) void {
    b3RecW_U32(buf, v);
}

pub export fn b3RecW_FILTER(buf: *Buffer, v: c.b3Filter) void {
    b3RecW_U64(buf, v.categoryBits);
    b3RecW_U64(buf, v.maskBits);
    b3RecW_I32(buf, v.groupIndex);
}

pub export fn b3RecW_MATERIAL(buf: *Buffer, v: c.b3SurfaceMaterial) void {
    b3RecW_F32(buf, v.friction);
    b3RecW_F32(buf, v.restitution);
    b3RecW_F32(buf, v.rollingResistance);
    b3RecW_VEC3(buf, v.tangentVelocity);
    b3RecW_U64(buf, v.userMaterialId);
    b3RecW_U32(buf, v.customColor);
}

pub export fn b3RecW_MASSDATA(buf: *Buffer, v: c.b3MassData) void {
    b3RecW_F32(buf, v.mass);
    b3RecW_VEC3(buf, v.center);
    b3RecW_MATRIX3(buf, v.inertia);
}

/// u16 length then the bytes; 0xFFFF for NULL. Static in the C, so not exported.
fn b3RecW_STR(buf: *Buffer, s: [*c]const u8) void {
    if (s == null) {
        b3RecW_U16(buf, 0xFFFF);
        return;
    }
    var len: usize = 0;
    while (s[len] != 0 and len < 65534) len += 1;
    b3RecW_U16(buf, @intCast(len));
    if (len > 0) b3RecBufAppend(buf, s, @intCast(len));
}

// Hand-written def helpers. Zero pointer and cookie fields before serializing.
// Readers call b3Default*Def() first to get the cookie, then overwrite fields.

// Tripwire: each def serializer below is paired with a reader in replay.zig, and the two must stay
// field-for-field in sync. Add a field to a def and the size changes, failing the matching check so
// the writer and reader both get updated. Only enforced on the 64-bit target; each def lists the
// single-precision and double-precision sizes (equal for most), so either build configuration passes.
comptime {
    const sizes = .{
        .{ c.b3ExplosionDef, 32, 48 },       .{ c.b3BodyDef, 112, 128 },            .{ c.b3ShapeDef, 120, 120 },
        .{ c.b3ParallelJointDef, 128, 128 }, .{ c.b3MotionLockJointDef, 120, 120 }, .{ c.b3DistanceJointDef, 160, 160 },
        .{ c.b3FilterJointDef, 112, 112 },   .{ c.b3MotorJointDef, 168, 168 },      .{ c.b3PrismaticJointDef, 152, 152 },
        .{ c.b3RevoluteJointDef, 160, 160 }, .{ c.b3SphericalJointDef, 184, 184 },  .{ c.b3WeldJointDef, 128, 128 },
        .{ c.b3WheelJointDef, 184, 184 },    .{ c.b3MoverJointDef, 128, 128 },      .{ c.b3PogoJointDef, 152, 152 },
        .{ c.b3TireJointDef, 200, 200 },
    };
    if (@sizeOf(*anyopaque) == 8) {
        for (sizes) |s| {
            if (@sizeOf(s[0]) != s[1] and @sizeOf(s[0]) != s[2])
                @compileError(@typeName(s[0]) ++ " changed: update its b3RecW_ writer and b3RecR_ reader together");
        }
    }
}

pub export fn b3RecW_EXPLOSIONDEF(buf: *Buffer, v: c.b3ExplosionDef) void {
    b3RecW_U64(buf, v.maskBits);
    b3RecW_POSITION(buf, v.position);
    b3RecW_F32(buf, v.radius);
    b3RecW_F32(buf, v.falloff);
    b3RecW_F32(buf, v.impulsePerArea);
}

pub export fn b3RecW_BODYDEF(buf: *Buffer, v: c.b3BodyDef) void {
    b3RecW_I32(buf, @bitCast(v.type));
    b3RecW_POSITION(buf, v.position);
    b3RecW_QUAT(buf, v.rotation);
    b3RecW_VEC3(buf, v.linearVelocity);
    b3RecW_VEC3(buf, v.angularVelocity);
    b3RecW_F32(buf, v.linearDamping);
    b3RecW_F32(buf, v.angularDamping);
    b3RecW_F32(buf, v.gravityScale);
    b3RecW_F32(buf, v.sleepThreshold);
    b3RecW_F32(buf, v.safetyFactor);
    b3RecW_STR(buf, v.name);
    // userData: not preserved
    b3RecW_U64(buf, 0);
    b3RecW_BOOL(buf, v.fixedRotation);
    b3RecW_BOOL(buf, v.enableSleep);
    b3RecW_BOOL(buf, v.isAwake);
    b3RecW_BOOL(buf, v.isBullet);
    b3RecW_BOOL(buf, v.isEnabled);
    b3RecW_BOOL(buf, v.allowFastRotation);
    b3RecW_BOOL(buf, v.enableContactRecycling);
    // internalValue omitted
}

pub export fn b3RecW_SHAPEDEF(buf: *Buffer, v: c.b3ShapeDef) void {
    b3RecW_STR(buf, v.name);

    // userData: not preserved
    b3RecW_U64(buf, 0);
    // Per-triangle materials: length-prefixed so the reader can rebuild the array.
    // Guard NULL so a default def (materialCount=0, materials=NULL) round-trips cleanly.
    const matCount: c_int = if (v.materials != null) v.materialCount else 0;
    b3RecW_I32(buf, matCount);
    for (0..@intCast(@max(matCount, 0))) |i| b3RecW_MATERIAL(buf, v.materials[i]);
    b3RecW_MATERIAL(buf, v.baseMaterial);
    b3RecW_F32(buf, v.density);
    b3RecW_F32(buf, v.explosionScale);
    b3RecW_FILTER(buf, v.filter);
    b3RecW_BOOL(buf, v.enableCustomFiltering);
    b3RecW_BOOL(buf, v.isSensor);
    b3RecW_BOOL(buf, v.enableSensorEvents);
    b3RecW_BOOL(buf, v.enableContactEvents);
    b3RecW_BOOL(buf, v.enableHitEvents);
    b3RecW_BOOL(buf, v.enablePreSolveEvents);
    b3RecW_BOOL(buf, v.invokeContactCreation);
    b3RecW_BOOL(buf, v.updateBodyMass);
    b3RecW_BOOL(buf, v.enableSpeculativeContact);
    // internalValue omitted
}

/// Joint defs share a base. Body ids are written as packed ids for replay remapping.
fn jointBase(buf: *Buffer, b: *const c.b3JointDef) void {
    // userData: not preserved
    b3RecW_U64(buf, 0);
    b3RecW_BODYID(buf, b.bodyIdA);
    b3RecW_BODYID(buf, b.bodyIdB);
    b3RecW_TRANSFORM(buf, b.localFrameA);
    b3RecW_TRANSFORM(buf, b.localFrameB);
    b3RecW_F32(buf, b.forceThreshold);
    b3RecW_F32(buf, b.torqueThreshold);
    b3RecW_F32(buf, b.constraintHertz);
    b3RecW_F32(buf, b.constraintDampingRatio);
    b3RecW_F32(buf, b.drawScale);
    b3RecW_BOOL(buf, b.collideConnected);
    // internalValue omitted
}

pub export fn b3RecW_PARALLELJOINTDEF(buf: *Buffer, v: c.b3ParallelJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_F32(buf, v.hertz);
    b3RecW_F32(buf, v.dampingRatio);
    b3RecW_F32(buf, v.maxTorque);
}

pub export fn b3RecW_MOTIONLOCKJOINTDEF(buf: *Buffer, v: c.b3MotionLockJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_BOOL(buf, v.lockLinearX);
    b3RecW_BOOL(buf, v.lockLinearY);
    b3RecW_BOOL(buf, v.lockLinearZ);
    b3RecW_BOOL(buf, v.lockAngularXY);
}

pub export fn b3RecW_DISTANCEJOINTDEF(buf: *Buffer, v: c.b3DistanceJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_F32(buf, v.length);
    b3RecW_BOOL(buf, v.enableSpring);
    b3RecW_F32(buf, v.lowerSpringForce);
    b3RecW_F32(buf, v.upperSpringForce);
    b3RecW_F32(buf, v.hertz);
    b3RecW_F32(buf, v.dampingRatio);
    b3RecW_BOOL(buf, v.enableLimit);
    b3RecW_F32(buf, v.minLength);
    b3RecW_F32(buf, v.maxLength);
    b3RecW_BOOL(buf, v.enableMotor);
    b3RecW_F32(buf, v.maxMotorForce);
    b3RecW_F32(buf, v.motorSpeed);
}

pub export fn b3RecW_FILTERJOINTDEF(buf: *Buffer, v: c.b3FilterJointDef) void {
    jointBase(buf, &v.base);
}

pub export fn b3RecW_MOTORJOINTDEF(buf: *Buffer, v: c.b3MotorJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_VEC3(buf, v.linearVelocity);
    b3RecW_F32(buf, v.maxVelocityForce);
    b3RecW_VEC3(buf, v.angularVelocity);
    b3RecW_F32(buf, v.maxVelocityTorque);
    b3RecW_F32(buf, v.linearHertz);
    b3RecW_F32(buf, v.linearDampingRatio);
    b3RecW_F32(buf, v.maxSpringForce);
    b3RecW_F32(buf, v.angularHertz);
    b3RecW_F32(buf, v.angularDampingRatio);
    b3RecW_F32(buf, v.maxSpringTorque);
}

pub export fn b3RecW_PRISMATICJOINTDEF(buf: *Buffer, v: c.b3PrismaticJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_BOOL(buf, v.enableSpring);
    b3RecW_F32(buf, v.hertz);
    b3RecW_F32(buf, v.dampingRatio);
    b3RecW_F32(buf, v.targetTranslation);
    b3RecW_BOOL(buf, v.enableLimit);
    b3RecW_F32(buf, v.lowerTranslation);
    b3RecW_F32(buf, v.upperTranslation);
    b3RecW_BOOL(buf, v.enableMotor);
    b3RecW_F32(buf, v.maxMotorForce);
    b3RecW_F32(buf, v.motorSpeed);
}

pub export fn b3RecW_REVOLUTEJOINTDEF(buf: *Buffer, v: c.b3RevoluteJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_F32(buf, v.targetAngle);
    b3RecW_BOOL(buf, v.enableSpring);
    b3RecW_F32(buf, v.hertz);
    b3RecW_F32(buf, v.dampingRatio);
    b3RecW_F32(buf, v.maxSpringTorque);
    b3RecW_BOOL(buf, v.enableLimit);
    b3RecW_F32(buf, v.lowerAngle);
    b3RecW_F32(buf, v.upperAngle);
    b3RecW_BOOL(buf, v.enableMotor);
    b3RecW_F32(buf, v.maxMotorTorque);
    b3RecW_F32(buf, v.motorSpeed);
}

pub export fn b3RecW_SPHERICALJOINTDEF(buf: *Buffer, v: c.b3SphericalJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_BOOL(buf, v.enableSpring);
    b3RecW_F32(buf, v.hertz);
    b3RecW_F32(buf, v.dampingRatio);
    b3RecW_QUAT(buf, v.targetRotation);
    b3RecW_BOOL(buf, v.enableConeLimit);
    b3RecW_F32(buf, v.coneAngle);
    b3RecW_BOOL(buf, v.enableTwistLimit);
    b3RecW_F32(buf, v.lowerTwistAngle);
    b3RecW_F32(buf, v.upperTwistAngle);
    b3RecW_BOOL(buf, v.enableMotor);
    b3RecW_F32(buf, v.maxMotorTorque);
    b3RecW_VEC3(buf, v.motorVelocity);
}

pub export fn b3RecW_WELDJOINTDEF(buf: *Buffer, v: c.b3WeldJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_F32(buf, v.linearHertz);
    b3RecW_F32(buf, v.angularHertz);
    b3RecW_F32(buf, v.linearDampingRatio);
    b3RecW_F32(buf, v.angularDampingRatio);
}

pub export fn b3RecW_WHEELJOINTDEF(buf: *Buffer, v: c.b3WheelJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_BOOL(buf, v.enableSuspensionSpring);
    b3RecW_F32(buf, v.suspensionHertz);
    b3RecW_F32(buf, v.suspensionDampingRatio);
    b3RecW_BOOL(buf, v.enableSuspensionLimit);
    b3RecW_F32(buf, v.lowerSuspensionLimit);
    b3RecW_F32(buf, v.upperSuspensionLimit);
    b3RecW_BOOL(buf, v.enableSpinMotor);
    b3RecW_F32(buf, v.maxSpinTorque);
    b3RecW_F32(buf, v.spinSpeed);
    b3RecW_BOOL(buf, v.enableSteering);
    b3RecW_F32(buf, v.steeringHertz);
    b3RecW_F32(buf, v.steeringDampingRatio);
    b3RecW_F32(buf, v.targetSteeringAngle);
    b3RecW_F32(buf, v.maxSteeringTorque);
    b3RecW_BOOL(buf, v.enableSteeringLimit);
    b3RecW_F32(buf, v.lowerSteeringLimit);
    b3RecW_F32(buf, v.upperSteeringLimit);
}

pub export fn b3RecW_MOVERJOINTDEF(buf: *Buffer, v: c.b3MoverJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_VEC3(buf, v.linearVelocity);
    b3RecW_F32(buf, v.maxForce);
}

pub export fn b3RecW_POGOJOINTDEF(buf: *Buffer, v: c.b3PogoJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_VEC3(buf, v.normal);
    b3RecW_F32(buf, v.hertz);
    b3RecW_F32(buf, v.dampingRatio);
    b3RecW_F32(buf, v.restLength);
    b3RecW_F32(buf, v.maxTensionForce);
    b3RecW_F32(buf, v.maxCompressionForce);
    b3RecW_F32(buf, v.impulse);
    b3RecW_F32(buf, v.velocity);
}

pub export fn b3RecW_TIREJOINTDEF(buf: *Buffer, v: c.b3TireJointDef) void {
    jointBase(buf, &v.base);
    b3RecW_VEC3(buf, v.normal);
    b3RecW_F32(buf, v.radius);
    b3RecW_F32(buf, v.halfWidth);
    b3RecW_F32(buf, v.maxSuspensionLength);
    b3RecW_F32(buf, v.restLength);
    b3RecW_F32(buf, v.suspensionHertz);
    b3RecW_F32(buf, v.suspensionDampingRatio);
    b3RecW_F32(buf, v.bumpDampingRatio);
    b3RecW_F32(buf, v.maxSuspensionForce);
    b3RecW_F32(buf, v.bumpStopHertz);
    b3RecW_F32(buf, v.bumpStopDampingRatio);
    b3RecW_F32(buf, v.lateralFriction);
    b3RecW_F32(buf, v.rollingFriction);
    b3RecW_F32(buf, v.rollingResistance);
    b3RecW_F32(buf, v.brakeForce);
    b3RecW_F32(buf, v.tireForceHeight);
    b3RecW_F32(buf, v.suspensionImpulse);
    b3RecW_F32(buf, v.stopImpulse);
    b3RecW_F32(buf, v.lateralImpulse);
    b3RecW_F32(buf, v.rollingImpulse);
}

/// b3RecW_<TAG>( buf, v ), the ARG( TAG, field ) expansion.
inline fn put(comptime tag: ops.Tag, buf: *Buffer, v: ops.CType(tag)) void {
    @field(@This(), "b3RecW_" ++ @tagName(tag))(buf, v);
}

// Query recording. A query collects a variable number of hits through a user callback, so the count
// is not known until the callback stops firing. The record is built in a local buffer with a
// reserved hit-count slot, then committed whole under the lock so concurrent query threads never
// interleave records in the shared buffer.

pub export fn b3RecReserveU32(buf: *Buffer) c_int {
    const offset = buf.size;
    const zero = [4]u8{ 0, 0, 0, 0 };
    b3RecBufAppend(buf, &zero, 4);
    return offset;
}

pub export fn b3RecPatchU32(buf: *Buffer, offset: c_int, v: u32) void {
    base.assert(offset >= 0 and offset + 4 <= buf.size);
    std.mem.writeInt(u32, buf.data[@intCast(offset)..][0..4], v, .little);
}

/// Frame and append one record into the buffer. Caller holds rec.lock.
fn commitRecordLocked(rec: *Recording, opcode: u8, payload: ?*const anyopaque, payloadSize: c_int) void {
    base.assert(payloadSize >= 0 and payloadSize < (1 << 24));
    b3RecW_U8(&rec.buffer, opcode);
    var sz: [3]u8 = undefined;
    std.mem.writeInt(u24, &sz, @truncate(@as(u32, @bitCast(payloadSize))), .little);
    b3RecBufAppend(&rec.buffer, &sz, 3);
    b3RecBufAppend(&rec.buffer, payload, payloadSize);
}

pub export fn b3RecCommitRecord(rec: *Recording, opcode: u8, payload: ?[*]const u8, payloadSize: c_int) void {
    c.b3LockMutex(rec.lock);
    commitRecordLocked(rec, opcode, payload, payloadSize);
    c.b3UnlockMutex(rec.lock);
}

pub export fn b3RecQueryBegin(w: *c.b3RecQueryWriter, context: ?*anyopaque, tagId: u64, tagName: [*c]const u8) void {
    w.buf = std.mem.zeroes(Buffer);
    w.userFcn.overlapFcn = null;
    w.userContext = context;
    w.hitCount = 0;
    w.countOffset = 0;
    w.tagId = tagId;
    w.tagName = tagName;
}

pub export fn b3RecQueryCommit(rec: *Recording, opcode: u8, w: *c.b3RecQueryWriter) void {
    c.b3LockMutex(rec.lock);
    // A tagged query writes its identity key right before the query record, under one lock so the pair
    // stays adjacent even with concurrent queries. The key is the hash of the caller (id, name), which
    // are interned once into the trailing tag table so the viewer can show them.
    const tagged = w.tagId != 0 or (w.tagName != null and w.tagName[0] != 0);
    if (tagged) {
        const key = b3HashQueryTag(w.tagId, w.tagName);
        b3RecInternTag(rec, key, w.tagId, w.tagName);
        var tagBuf = std.mem.zeroes(Buffer);
        b3RecW_U64(&tagBuf, key);
        commitRecordLocked(rec, c.b3_recOpQueryTag, tagBuf.data, tagBuf.size);
        b3RecBufFree(&tagBuf);
    }
    commitRecordLocked(rec, opcode, w.buf.data, w.buf.size);
    c.b3UnlockMutex(rec.lock);
    b3RecBufFree(&w.buf);
}

pub export fn b3RecOverlapTrampoline(id: c.b3ShapeId, ctx: ?*anyopaque) bool {
    const w: *c.b3RecQueryWriter = @ptrCast(@alignCast(ctx));
    // The user fcn is NULL for an unfiltered mover cast: accept all, still record the decision so
    // replay reproduces the same per-shape accept stream.
    const ret = if (w.userFcn.overlapFcn) |f| f(id, w.userContext) else true;
    b3RecW_SHAPEID(&w.buf, id);
    b3RecW_BOOL(&w.buf, ret);
    w.hitCount += 1;
    return ret;
}

pub export fn b3RecCastTrampoline(id: c.b3ShapeId, point: c.b3Pos, normal: c.b3Vec3, fraction: f32, userMaterialId: u64, triangleIndex: c_int, childIndex: c_int, ctx: ?*anyopaque) f32 {
    const w: *c.b3RecQueryWriter = @ptrCast(@alignCast(ctx));
    const ret = w.userFcn.castFcn.?(id, point, normal, fraction, userMaterialId, triangleIndex, childIndex, w.userContext);
    b3RecW_SHAPEID(&w.buf, id);
    b3RecW_POSITION(&w.buf, point);
    b3RecW_VEC3(&w.buf, normal);
    b3RecW_F32(&w.buf, fraction);
    b3RecW_U64(&w.buf, userMaterialId);
    b3RecW_I32(&w.buf, triangleIndex);
    b3RecW_I32(&w.buf, childIndex);
    b3RecW_F32(&w.buf, ret);
    w.hitCount += 1;
    return ret;
}

/// 3D delivers every plane for one shape in a single call. Record the shape, its plane count, each
/// plane, then the user return so replay reproduces the same per-shape batch. One hit per shape.
pub export fn b3RecPlaneTrampoline(id: c.b3ShapeId, planes: [*c]const c.b3PlaneResult, planeCount: c_int, ctx: ?*anyopaque) bool {
    const w: *c.b3RecQueryWriter = @ptrCast(@alignCast(ctx));
    const ret = w.userFcn.planeFcn.?(id, planes, planeCount, w.userContext);
    b3RecW_SHAPEID(&w.buf, id);
    b3RecW_I32(&w.buf, planeCount);
    for (0..@intCast(@max(planeCount, 0))) |i| b3RecW_PLANERESULT(&w.buf, planes[i]);
    b3RecW_BOOL(&w.buf, ret);
    w.hitCount += 1;
    return ret;
}

// Record framing

pub export fn b3RecBeginRecord(rec: *Recording, opcode: u8) void {
    b3RecW_U8(&rec.buffer, opcode);
    rec.recordStart = rec.buffer.size;
    // Reserve 3 bytes for the u24 payload size, backpatched in b3RecEndRecord.
    const zero = [3]u8{ 0, 0, 0 };
    b3RecBufAppend(&rec.buffer, &zero, 3);
}

pub export fn b3RecEndRecord(rec: *Recording) void {
    const payloadSize = rec.buffer.size - rec.recordStart - 3;
    base.assert(payloadSize >= 0 and payloadSize < (1 << 24));
    const p = rec.buffer.data[@intCast(rec.recordStart)..][0..3];
    std.mem.writeInt(u24, p, @truncate(@as(u32, @bitCast(payloadSize))), .little);
}

/// The writers recording_ops.inl generated for one op.
fn Writers(comptime op: ops.Op) type {
    const A = ops.Args(op);
    return struct {
        /// b3RecWriteArgs_<Name>: the args, no framing.
        fn args(rec: *Recording, a: *const A) callconv(.c) void {
            inline for (op.args) |arg| put(arg[0], &rec.buffer, @field(a, arg[1]));
        }

        /// b3RecWrite_<Name>. Setters may run on threads that each own a distinct object, so hold
        /// the lock across the whole record. Without it a concurrent writer splices its bytes
        /// between our begin and end and the record desyncs replay. Same lock the query commit
        /// path takes.
        fn record(rec: *Recording, a: *const A) callconv(.c) void {
            c.b3LockMutex(rec.lock);
            b3RecBeginRecord(rec, op.code);
            args(rec, a);
            b3RecEndRecord(rec);
            c.b3UnlockMutex(rec.lock);
        }

        /// b3RecWriteRet_<Name>: a create op, with its returned id appended inside the record.
        fn recordWithId(rec: *Recording, a: *const A, id: ops.CType(op.ret.?)) callconv(.c) void {
            c.b3LockMutex(rec.lock);
            b3RecBeginRecord(rec, op.code);
            args(rec, a);
            put(op.ret.?, &rec.buffer, id);
            b3RecEndRecord(rec);
            c.b3UnlockMutex(rec.lock);
        }
    };
}

comptime {
    for (ops.list) |op| {
        const w = Writers(op);
        @export(&w.args, .{ .name = "b3RecWriteArgs_" ++ op.name });
        @export(&w.record, .{ .name = "b3RecWrite_" ++ op.name });
        if (op.ret != null) @export(&w.recordWithId, .{ .name = "b3RecWriteRet_" ++ op.name });
    }
}

// Geometry registry

/// Content hash to chain head, so dedup is near O(1). Colliding hashes share a head and are walked
/// through b3GeometryEntry.hashNext, so the byteCount + memcmp check always finds an existing blob.
const GeometryHashMap = verstable.Map(u64, u32, verstable.hashInteger, verstable.cmprInteger);

/// Append a fresh entry and splice it onto the front of its hash chain. The map value is the chain head.
fn registryPush(reg: *c.b3GeometryRegistry, map: *GeometryHashMap.Table, itr: GeometryHashMap.Itr, hashPresent: bool, kind: c.b3GeometryKind, contentHash: u64, bytes: [*]const u8, byteCount: c_int) u32 {
    base.assert(byteCount > 0);
    const n: usize = @intCast(byteCount);
    const copy: [*]u8 = @ptrCast(c.b3Alloc(n).?);
    @memcpy(copy[0..n], bytes[0..n]);

    const id: u32 = @intCast(reg.entries.count);
    const entry = array.emplace(&reg.entries);
    entry.contentHash = contentHash;
    entry.id = id;
    entry.kind = kind;
    entry.byteCount = byteCount;
    entry.bytes = copy;
    entry.hashNext = if (hashPresent) @intCast(itr.data.*.val) else c.B3_NULL_INDEX;

    if (hashPresent) {
        itr.data.*.val = id;
    } else {
        _ = GeometryHashMap.insert(map, contentHash, id);
    }
    return id;
}

fn registryMap(reg: *c.b3GeometryRegistry) *GeometryHashMap.Table {
    if (reg.dedupMap == null) {
        const fresh: *GeometryHashMap.Table = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(GeometryHashMap.Table))));
        GeometryHashMap.init(fresh);
        reg.dedupMap = fresh;
    }
    return @ptrCast(@alignCast(reg.dedupMap));
}

pub export fn b3InternGeometry(reg: *c.b3GeometryRegistry, kind: c.b3GeometryKind, contentHash: u64, bytes: [*]const u8, byteCount: c_int) u32 {
    const map = registryMap(reg);

    const itr = GeometryHashMap.get(map, contentHash);
    const hashPresent = !GeometryHashMap.isEnd(itr);
    if (hashPresent) {
        // Walk every entry sharing this hash so a collision still finds the identical blob.
        var index: c_int = @intCast(itr.data.*.val);
        while (index != c.B3_NULL_INDEX) : (index = reg.entries.data[@intCast(index)].hashNext) {
            const e = &reg.entries.data[@intCast(index)];
            if (e.byteCount == byteCount and std.mem.eql(u8, e.bytes[0..@intCast(byteCount)], bytes[0..@intCast(byteCount)])) {
                return e.id;
            }
        }
    }

    return registryPush(reg, map, itr, hashPresent, kind, contentHash, bytes, byteCount);
}

pub export fn b3AppendGeometry(reg: *c.b3GeometryRegistry, kind: c.b3GeometryKind, contentHash: u64, bytes: [*]const u8, byteCount: c_int) u32 {
    const map = registryMap(reg);
    const itr = GeometryHashMap.get(map, contentHash);
    const hashPresent = !GeometryHashMap.isEnd(itr);
    return registryPush(reg, map, itr, hashPresent, kind, contentHash, bytes, byteCount);
}

pub export fn b3FreeRegistry(reg: *c.b3GeometryRegistry) void {
    for (0..@intCast(reg.entries.count)) |i| {
        c.b3Free(reg.entries.data[i].bytes, @intCast(reg.entries.data[i].byteCount));
    }

    array.destroy(&reg.entries);

    if (reg.dedupMap != null) {
        const map: *GeometryHashMap.Table = @ptrCast(@alignCast(reg.dedupMap));
        GeometryHashMap.cleanup(map);
        c.b3Free(map, @sizeOf(GeometryHashMap.Table));
    }
    reg.dedupMap = null;
}

pub export fn b3HashQueryTag(id: u64, name: [*c]const u8) u64 {
    const prime: u64 = c.B3_SNAP_FNV_PRIME;
    var h: u64 = c.B3_SNAP_FNV_INIT;
    for (0..8) |i| h = (h ^ ((id >> @intCast(8 * i)) & 0xFF)) *% prime;
    if (name != null) {
        var i: usize = 0;
        while (name[i] != 0) : (i += 1) h = (h ^ name[i]) *% prime;
    }
    // Never 0 so the key doubles as the tagged flag.
    return if (h != 0) h else 1;
}

/// Tag key to tag index, so interning a query tag is O(1) rather than a linear scan over the tag table.
const RecTagMap = verstable.Map(u64, u32, verstable.hashInteger, verstable.cmprInteger);

fn recTags(rec: *Recording) *RecTagMap.Table {
    if (rec.tagMap == null) {
        const fresh: *RecTagMap.Table = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(RecTagMap.Table))));
        RecTagMap.init(fresh);
        rec.tagMap = fresh;
    }
    return @ptrCast(@alignCast(rec.tagMap));
}

fn freeTagMap(rec: *Recording) void {
    const map: *RecTagMap.Table = @ptrCast(@alignCast(rec.tagMap));
    RecTagMap.cleanup(map);
    c.b3Free(map, @sizeOf(RecTagMap.Table));
}

pub export fn b3RecInternTag(rec: *Recording, key: u64, id: u64, name: [*c]const u8) void {
    const map = recTags(rec);
    if (!RecTagMap.isEnd(RecTagMap.get(map, key))) return; // first id/name for a key wins

    if (rec.tagCount == rec.tagCapacity) {
        const newCap: c_int = if (rec.tagCapacity == 0) 8 else 2 * rec.tagCapacity;
        const tagSize: c_int = @sizeOf(c.b3RecTag);
        rec.tags = @ptrCast(@alignCast(c.b3GrowAlloc(rec.tags, rec.tagCapacity * tagSize, newCap * tagSize)));
        rec.tagCapacity = newCap;
    }

    const index: u32 = @intCast(rec.tagCount);
    const tag = &rec.tags[@intCast(rec.tagCount)];
    rec.tagCount += 1;
    tag.key = key;
    tag.id = id;
    var n: usize = 0;
    while (name != null and name[n] != 0 and n < c.B3_MAX_QUERY_NAME_LENGTH) : (n += 1) tag.queryName[n] = name[n];
    tag.queryName[n] = 0;
    _ = RecTagMap.insert(map, key, index);
}

/// Write the trailing registry block: u32 entryCount then per-entry { u8 kind, u32 byteCount, bytes },
/// followed by the query-tag table { u32 tagCount, per-tag u64 key, u64 id, STR name }. A reader
/// built before the tag table stops after the geometry entries and ignores the trailing tag bytes.
pub export fn b3RecWriteRegistry(rec: *Recording) void {
    b3RecW_U32(&rec.buffer, @intCast(rec.registry.entries.count));
    for (0..@intCast(rec.registry.entries.count)) |i| {
        const e = &rec.registry.entries.data[i];
        b3RecW_U8(&rec.buffer, @intCast(e.kind));
        b3RecW_U32(&rec.buffer, @intCast(e.byteCount));
        b3RecBufAppend(&rec.buffer, e.bytes, e.byteCount);
    }

    b3RecW_U32(&rec.buffer, @intCast(rec.tagCount));
    for (0..@intCast(rec.tagCount)) |i| {
        b3RecW_U64(&rec.buffer, rec.tags[i].key);
        b3RecW_U64(&rec.buffer, rec.tags[i].id);
        b3RecW_STR(&rec.buffer, &rec.tags[i].queryName);
    }
}

// Lifecycle

pub export fn b3CreateRecording(byteCapacity: c_int) *Recording {
    const rec: *Recording = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(Recording)).?));
    rec.* = std.mem.zeroes(Recording);

    const initCap: c_int = if (byteCapacity > 0) byteCapacity else 65536;
    rec.buffer.data = @ptrCast(c.b3Alloc(@intCast(initCap)));
    rec.buffer.capacity = initCap;
    rec.buffer.size = 0;
    rec.lock = c.b3CreateMutex();
    return rec;
}

pub export fn b3DestroyRecording(recording: ?*Recording) void {
    const rec = recording orelse return;

    b3RecBufFree(&rec.buffer);
    b3FreeRegistry(&rec.registry);
    if (rec.tags != null) c.b3Free(rec.tags, @as(usize, @intCast(rec.tagCapacity)) * @sizeOf(c.b3RecTag));
    if (rec.tagMap != null) freeTagMap(rec);
    c.b3DestroyMutex(rec.lock);
    c.b3Free(rec, @sizeOf(Recording));
}

pub export fn b3Recording_GetData(recording: *const Recording) [*c]const u8 {
    return recording.buffer.data;
}

pub export fn b3Recording_GetSize(recording: *const Recording) c_int {
    return recording.buffer.size;
}

pub export fn b3RecAccumulateBounds(rec: *Recording, bounds: c.b3AABB) void {
    rec.accumulatedBounds = if (rec.haveBounds) c.b3AABB_Union(rec.accumulatedBounds, bounds) else bounds;
    rec.haveBounds = true;
}

/// The public id of a world: index1 is the slot plus one, truncated to u16 as the C does.
fn worldIdOf(world: *const c.b3World) c.b3WorldId {
    return .{ .index1 = @truncate(@as(u32, world.worldId) + 1), .generation = world.generation };
}

pub export fn b3StartRecordingIntoBuffer(world: *c.b3World, recording: *Recording) void {
    // Reset so a recording handle can be reused for a fresh session
    recording.buffer.size = 0;
    recording.recordStart = 0;
    recording.haveBounds = false;
    b3FreeRegistry(&recording.registry);
    if (recording.tags != null) {
        c.b3Free(recording.tags, @as(usize, @intCast(recording.tagCapacity)) * @sizeOf(c.b3RecTag));
        recording.tags = null;
    }
    if (recording.tagMap != null) {
        freeTagMap(recording);
        recording.tagMap = null;
    }
    recording.tagCount = 0;
    recording.tagCapacity = 0;

    var hdr = std.mem.zeroes(c.b3RecHeader);
    hdr.magic = c.B3_REC_MAGIC;
    hdr.versionMajor = c.B3_REC_VERSION_MAJOR;
    hdr.versionMinor = c.B3_REC_VERSION_MINOR;
    hdr.pointerWidth = @sizeOf(*anyopaque);
    hdr.bigEndian = 0;
    hdr.validationEnabled = if (c.B3_ENABLE_VALIDATION != 0) 1 else 0;
    hdr.lengthScale = c.b3GetLengthUnitsPerMeter();
    hdr.registryOffset = 0; // backpatched in b3StopRecordingInternal
    hdr.registryByteCount = 0;

    world.recording = recording;

    // Every recording is snapshot-seeded. The seed blob follows the header so replay restores in
    // place and the world id stays stable across a restart or backward scrub. An empty world still
    // serializes a valid blob, so there is no from-creation special case.
    var snapBuf = std.mem.zeroes(Buffer);
    _ = c.b3SerializeWorld(world, &snapBuf, recording);
    hdr.snapshotSize = @intCast(snapBuf.size);

    b3RecBufAppend(&recording.buffer, &hdr, @sizeOf(c.b3RecHeader));
    b3RecBufAppend(&recording.buffer, snapBuf.data, snapBuf.size);
    b3RecBufFree(&snapBuf);

    // Anchor the recording with the current world state hash so replay can assert
    // determinism from the very first step.
    const stateHash: c.b3RecArgs_StateHash = .{ .world = worldIdOf(world), .hash = b3HashWorldState(world) };
    c.b3RecWrite_StateHash(recording, &stateHash);
}

pub export fn b3StopRecordingInternal(world: *c.b3World) void {
    if (world.recording == null) return;
    const rec: *Recording = world.recording;
    world.recording = null;

    // Write accumulated bounds so a viewer can frame the whole recorded motion
    var rb = std.mem.zeroes(c.b3RecArgs_RecordingBounds);
    if (rec.haveBounds) rb.bounds = rec.accumulatedBounds;
    c.b3RecWrite_RecordingBounds(rec, &rb);

    // End-of-stream marker; the buffer is now self-contained
    const a: c.b3RecArgs_DestroyWorld = .{ .world = worldIdOf(world) };
    c.b3RecWrite_DestroyWorld(rec, &a);

    // Write the trailing registry block
    const registryOffset = rec.buffer.size;
    b3RecWriteRegistry(rec);
    const registryByteCount = rec.buffer.size - registryOffset;

    // Little-endian backpatch of registryOffset and registryByteCount into the header in place;
    // @offsetOf keeps this correct if the header layout shifts
    const hdrBytes = rec.buffer.data;
    std.mem.writeInt(u64, hdrBytes[@offsetOf(c.b3RecHeader, "registryOffset")..][0..8], @intCast(registryOffset), .little);
    std.mem.writeInt(u64, hdrBytes[@offsetOf(c.b3RecHeader, "registryByteCount")..][0..8], @intCast(registryByteCount), .little);
}

// Convenience file I/O

pub export fn b3SaveRecordingToFile(recording: ?*const Recording, path: [*c]const u8) bool {
    const rec = recording orelse return false;
    if (path == null) return false;

    const f = c.fopen(path, "wb");
    if (f == null) return false;

    const written = c.fwrite(rec.buffer.data, 1, @intCast(rec.buffer.size), f);
    _ = c.fclose(f);
    return written == @as(usize, @intCast(rec.buffer.size));
}

pub export fn b3LoadRecordingFromFile(path: [*c]const u8) ?*Recording {
    if (path == null) return null;

    const f = c.fopen(path, "rb");
    if (f == null) return null;

    if (c.fseek(f, 0, c.SEEK_END) != 0) {
        _ = c.fclose(f);
        return null;
    }

    const fileSize = c.ftell(f);
    // Anything smaller than the fixed header can't be a recording
    if (fileSize < @sizeOf(c.b3RecHeader) or fileSize > std.math.maxInt(c_int)) {
        _ = c.fclose(f);
        return null;
    }
    _ = c.fseek(f, 0, c.SEEK_SET);

    const rec = b3CreateRecording(@intCast(fileSize));
    const readSize = c.fread(rec.buffer.data, 1, @intCast(fileSize), f);
    _ = c.fclose(f);

    if (readSize != @as(usize, @intCast(fileSize))) {
        b3DestroyRecording(rec);
        return null;
    }

    // Validate magic so a wrong file fails at load rather than deep in the player
    var hdr: c.b3RecHeader = undefined;
    @memcpy(std.mem.asBytes(&hdr), rec.buffer.data[0..@sizeOf(c.b3RecHeader)]);
    if (hdr.magic != c.B3_REC_MAGIC) {
        b3DestroyRecording(rec);
        return null;
    }

    rec.buffer.size = @intCast(fileSize);
    return rec;
}

// Geometry interning helpers

fn internBlob(rec: *Recording, kind: c.b3GeometryKind, blob: *const anyopaque, byteCount: c_int) u32 {
    const bytes: [*]const u8 = @ptrCast(blob);
    const h = c.b3Hash64NonZero(bytes, byteCount);
    return b3InternGeometry(&rec.registry, kind, h, bytes, byteCount);
}

pub export fn b3RecInternHull(rec: *Recording, hull: *const c.b3HullData) u32 {
    return internBlob(rec, c.b3_geometryHull, hull, hull.byteCount);
}

pub export fn b3RecInternMesh(rec: *Recording, mesh: *const c.b3MeshData) u32 {
    return internBlob(rec, c.b3_geometryMesh, mesh, mesh.byteCount);
}

pub export fn b3RecInternHeightField(rec: *Recording, hf: *const c.b3HeightFieldData) u32 {
    return internBlob(rec, c.b3_geometryHeightField, hf, hf.byteCount);
}

pub export fn b3RecInternCompound(rec: *Recording, compound: *const c.b3CompoundData) u32 {
    return internBlob(rec, c.b3_geometryCompound, compound, compound.byteCount);
}

/// FNV-1a over one float's bits, the C's B3_HASH_FLOAT.
fn hashFloat(hash: u64, f: f32) u64 {
    return (hash ^ @as(u32, @bitCast(f))) *% @as(u64, c.B3_SNAP_FNV_PRIME);
}

/// Deterministic hash over all body transforms and velocities. Called by both recorder and
/// replayer to verify the simulation reproduces exactly.
pub export fn b3HashWorldState(world: *c.b3World) u64 {
    var hash: u64 = c.B3_SNAP_FNV_INIT;

    const bodyCount: usize = @intCast(world.bodies.count);
    for (0..bodyCount) |i| {
        const body = &world.bodies.data[i];
        // Free or never-used slot
        if (body.id != i) continue;

        const sim = c.b3GetBodySim(world, body);
        hash = c.b3FnvMixPosition(hash, sim.*.transform.p);
        hash = hashFloat(hash, sim.*.transform.q.v.x);
        hash = hashFloat(hash, sim.*.transform.q.v.y);
        hash = hashFloat(hash, sim.*.transform.q.v.z);
        hash = hashFloat(hash, sim.*.transform.q.s);

        const state = c.b3GetBodyState(world, body);
        if (state != null) {
            hash = hashFloat(hash, state.*.linearVelocity.x);
            hash = hashFloat(hash, state.*.linearVelocity.y);
            hash = hashFloat(hash, state.*.linearVelocity.z);
            hash = hashFloat(hash, state.*.angularVelocity.x);
            hash = hashFloat(hash, state.*.angularVelocity.y);
            hash = hashFloat(hash, state.*.angularVelocity.z);
        }
    }

    return hash;
}
