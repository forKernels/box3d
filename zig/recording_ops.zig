//! src/recording_ops.inl as Zig: the op manifest that recording.zig expands into writers and
//! replay.zig into its dispatch switch. The C header still expands the .inl into the arg structs
//! (b3RecArgs_*) and opcode enum the remaining C call sites use; the comptime block at the end
//! checks this table against them field by field, so the two cannot drift apart.
const std = @import("std");
const c = @import("base.zig").c;

/// The ARG tags recording_ops.inl uses. Each names a b3RecCType_<TAG>, a b3RecW_<TAG> writer and a b3RecR_<TAG> reader.
pub const Tag = enum {
    BOOL,
    I32,
    U64,
    F32,
    VEC3,
    QUAT,
    TRANSFORM,
    POSITION,
    WORLDXF,
    AABB,
    SPHERE,
    CAPSULE,
    QUERYFILTER,
    SHAPEPROXY,
    GEOMID,
    FILTER,
    MATERIAL,
    MASSDATA,
    STR,
    WORLDID,
    BODYID,
    SHAPEID,
    JOINTID,
    BODYDEF,
    SHAPEDEF,
    EXPLOSIONDEF,
    PARALLELJOINTDEF,
    MOTIONLOCKJOINTDEF,
    DISTANCEJOINTDEF,
    FILTERJOINTDEF,
    MOTORJOINTDEF,
    PRISMATICJOINTDEF,
    REVOLUTEJOINTDEF,
    SPHERICALJOINTDEF,
    WELDJOINTDEF,
    WHEELJOINTDEF,
    MOVERJOINTDEF,
    POGOJOINTDEF,
    TIREJOINTDEF,
};

pub fn CType(comptime tag: Tag) type {
    return @field(c, "b3RecCType_" ++ @tagName(tag));
}

/// ARG( TAG, field )
pub const Arg = struct { Tag, [:0]const u8 };

/// B3_REC_OP( op, Name, RET, ARGS ). `ret` is the id a create op appends after its args
/// (RET_BODYID/RET_SHAPEID/RET_JOINTID), null for RET_NONE.
pub const Op = struct {
    code: u8,
    name: [:0]const u8,
    ret: ?Tag,
    args: []const Arg,
};

/// The C arg struct recording.h generated for this op.
pub fn Args(comptime o: Op) type {
    return @field(c, "b3RecArgs_" ++ o.name);
}

fn op(code: u8, name: [:0]const u8, ret: ?Tag, args: []const Arg) Op {
    return .{ .code = code, .name = name, .ret = ret, .args = args };
}

/// Same order and opcodes as recording_ops.inl; see its header comment for the opcode ranges.
pub const list = [_]Op{
    op(0x01, "DestroyWorld", null, &.{.{ .WORLDID, "world" }}),
    op(0x80, "Step", null, &.{ .{ .WORLDID, "world" }, .{ .F32, "dt" }, .{ .I32, "subStepCount" } }),
    op(0x02, "WorldEnableSleeping", null, &.{ .{ .WORLDID, "world" }, .{ .BOOL, "flag" } }),
    op(0x03, "WorldEnableContinuous", null, &.{ .{ .WORLDID, "world" }, .{ .BOOL, "flag" } }),
    op(0x04, "WorldSetRestitutionThreshold", null, &.{ .{ .WORLDID, "world" }, .{ .F32, "value" } }),
    op(0x05, "WorldSetHitEventThreshold", null, &.{ .{ .WORLDID, "world" }, .{ .F32, "value" } }),
    op(0x06, "WorldSetGravity", null, &.{ .{ .WORLDID, "world" }, .{ .VEC3, "gravity" } }),
    op(0x07, "WorldExplode", null, &.{ .{ .WORLDID, "world" }, .{ .EXPLOSIONDEF, "def" } }),
    op(0x08, "WorldSetContactTuning", null, &.{ .{ .WORLDID, "world" }, .{ .F32, "hertz" }, .{ .F32, "dampingRatio" }, .{ .F32, "contactSpeed" } }),
    op(0x09, "WorldSetContactRecycleDistance", null, &.{ .{ .WORLDID, "world" }, .{ .F32, "recycleDistance" } }),
    op(0x0A, "WorldSetMaximumLinearSpeed", null, &.{ .{ .WORLDID, "world" }, .{ .F32, "maximumLinearSpeed" } }),
    op(0x0B, "WorldEnableWarmStarting", null, &.{ .{ .WORLDID, "world" }, .{ .BOOL, "flag" } }),
    op(0x0C, "WorldRebuildStaticTree", null, &.{.{ .WORLDID, "world" }}),
    op(0x0D, "WorldEnableSpeculative", null, &.{ .{ .WORLDID, "world" }, .{ .BOOL, "flag" } }),
    op(0x0E, "WorldSetRestitutionIterations", null, &.{ .{ .WORLDID, "world" }, .{ .I32, "iterations" } }),
    op(0x0F, "WorldEnableRestitutionPropagation", null, &.{ .{ .WORLDID, "world" }, .{ .BOOL, "flag" } }),
    op(0x70, "WorldSetIsotropicInertiaTolerance", null, &.{ .{ .WORLDID, "world" }, .{ .F32, "tolerance" } }),
    op(0x10, "CreateBody", .BODYID, &.{ .{ .WORLDID, "world" }, .{ .BODYDEF, "def" } }),
    op(0x11, "DestroyBody", null, &.{.{ .BODYID, "body" }}),
    op(0x20, "BodySetTransform", null, &.{ .{ .BODYID, "body" }, .{ .POSITION, "position" }, .{ .QUAT, "rotation" } }),
    op(0x21, "BodySetLinearVelocity", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "v" } }),
    op(0x22, "BodySetType", null, &.{ .{ .BODYID, "body" }, .{ .I32, "type" } }),
    op(0x23, "BodySetName", null, &.{ .{ .BODYID, "body" }, .{ .STR, "name" } }),
    op(0x24, "BodySetAngularVelocity", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "w" } }),
    op(0x25, "BodySetTargetTransform", null, &.{ .{ .BODYID, "body" }, .{ .WORLDXF, "target" }, .{ .F32, "timeStep" }, .{ .BOOL, "wake" } }),
    op(0x26, "BodyApplyForce", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "force" }, .{ .POSITION, "point" }, .{ .BOOL, "wake" } }),
    op(0x27, "BodyApplyForceToCenter", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "force" }, .{ .BOOL, "wake" } }),
    op(0x28, "BodyApplyTorque", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "torque" }, .{ .BOOL, "wake" } }),
    op(0x29, "BodyApplyLinearImpulse", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "impulse" }, .{ .POSITION, "point" }, .{ .BOOL, "wake" } }),
    op(0x2A, "BodyApplyLinearImpulseToCenter", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "impulse" }, .{ .BOOL, "wake" } }),
    op(0x2B, "BodyApplyAngularImpulse", null, &.{ .{ .BODYID, "body" }, .{ .VEC3, "impulse" }, .{ .BOOL, "wake" } }),
    op(0x2C, "BodySetMassData", null, &.{ .{ .BODYID, "body" }, .{ .MASSDATA, "massData" } }),
    op(0x2D, "BodyApplyMassFromShapes", null, &.{.{ .BODYID, "body" }}),
    op(0x2E, "BodySetLinearDamping", null, &.{ .{ .BODYID, "body" }, .{ .F32, "damping" } }),
    op(0x2F, "BodySetAngularDamping", null, &.{ .{ .BODYID, "body" }, .{ .F32, "damping" } }),
    op(0x30, "BodySetGravityScale", null, &.{ .{ .BODYID, "body" }, .{ .F32, "scale" } }),
    op(0x31, "BodySetAwake", null, &.{ .{ .BODYID, "body" }, .{ .BOOL, "awake" } }),
    op(0x32, "BodyEnableSleep", null, &.{ .{ .BODYID, "body" }, .{ .BOOL, "flag" } }),
    op(0x33, "BodySetSleepThreshold", null, &.{ .{ .BODYID, "body" }, .{ .F32, "threshold" } }),
    op(0x34, "BodyDisable", null, &.{.{ .BODYID, "body" }}),
    op(0x35, "BodyEnable", null, &.{.{ .BODYID, "body" }}),
    op(0x36, "BodySetFixedRotation", null, &.{ .{ .BODYID, "body" }, .{ .BOOL, "flag" } }),
    op(0x37, "BodySetBullet", null, &.{ .{ .BODYID, "body" }, .{ .BOOL, "flag" } }),
    op(0x38, "BodyEnableContactRecycling", null, &.{ .{ .BODYID, "body" }, .{ .BOOL, "flag" } }),
    op(0x39, "BodyEnableHitEvents", null, &.{ .{ .BODYID, "body" }, .{ .BOOL, "flag" } }),
    op(0x3A, "BodyAllowFastRotation", null, &.{ .{ .BODYID, "body" }, .{ .BOOL, "flag" } }),
    op(0x3B, "BodySetSafetyFactor", null, &.{ .{ .BODYID, "body" }, .{ .F32, "value" } }),
    op(0x40, "CreateSphereShape", .SHAPEID, &.{ .{ .BODYID, "body" }, .{ .SHAPEDEF, "def" }, .{ .SPHERE, "sphere" } }),
    op(0x41, "CreateCapsuleShape", .SHAPEID, &.{ .{ .BODYID, "body" }, .{ .SHAPEDEF, "def" }, .{ .CAPSULE, "capsule" } }),
    op(0x42, "CreateHullShape", .SHAPEID, &.{ .{ .BODYID, "body" }, .{ .SHAPEDEF, "def" }, .{ .GEOMID, "geometryId" } }),
    op(0x43, "CreateMeshShape", .SHAPEID, &.{ .{ .BODYID, "body" }, .{ .SHAPEDEF, "def" }, .{ .GEOMID, "geometryId" }, .{ .VEC3, "scale" } }),
    op(0x44, "CreateHeightFieldShape", .SHAPEID, &.{ .{ .BODYID, "body" }, .{ .SHAPEDEF, "def" }, .{ .GEOMID, "geometryId" } }),
    op(0x45, "CreateCompoundShape", .SHAPEID, &.{ .{ .BODYID, "body" }, .{ .SHAPEDEF, "def" }, .{ .GEOMID, "geometryId" } }),
    op(0x46, "DestroyShape", null, &.{ .{ .SHAPEID, "shape" }, .{ .BOOL, "updateBodyMass" } }),
    op(0x50, "ShapeSetDensity", null, &.{ .{ .SHAPEID, "shape" }, .{ .F32, "density" }, .{ .BOOL, "updateBodyMass" } }),
    op(0x51, "ShapeSetFriction", null, &.{ .{ .SHAPEID, "shape" }, .{ .F32, "friction" } }),
    op(0x52, "ShapeSetRestitution", null, &.{ .{ .SHAPEID, "shape" }, .{ .F32, "restitution" } }),
    op(0x53, "ShapeSetSurfaceMaterial", null, &.{ .{ .SHAPEID, "shape" }, .{ .MATERIAL, "material" } }),
    op(0x54, "ShapeSetFilter", null, &.{ .{ .SHAPEID, "shape" }, .{ .FILTER, "filter" }, .{ .BOOL, "invokeContacts" } }),
    op(0x55, "ShapeEnableSensorEvents", null, &.{ .{ .SHAPEID, "shape" }, .{ .BOOL, "flag" } }),
    op(0x56, "ShapeEnableContactEvents", null, &.{ .{ .SHAPEID, "shape" }, .{ .BOOL, "flag" } }),
    op(0x57, "ShapeEnablePreSolveEvents", null, &.{ .{ .SHAPEID, "shape" }, .{ .BOOL, "flag" } }),
    op(0x58, "ShapeEnableHitEvents", null, &.{ .{ .SHAPEID, "shape" }, .{ .BOOL, "flag" } }),
    op(0x59, "ShapeSetSphere", null, &.{ .{ .SHAPEID, "shape" }, .{ .SPHERE, "sphere" } }),
    op(0x5A, "ShapeSetCapsule", null, &.{ .{ .SHAPEID, "shape" }, .{ .CAPSULE, "capsule" } }),
    op(0x5B, "ShapeApplyWind", null, &.{ .{ .SHAPEID, "shape" }, .{ .VEC3, "wind" }, .{ .F32, "drag" }, .{ .F32, "lift" }, .{ .F32, "maxSpeed" }, .{ .BOOL, "wake" } }),
    op(0x5C, "ShapeSetName", null, &.{ .{ .SHAPEID, "shape" }, .{ .STR, "name" } }),
    op(0x5D, "ShapeSetMeshMaterial", null, &.{ .{ .SHAPEID, "shape" }, .{ .MATERIAL, "material" }, .{ .I32, "index" } }),
    op(0x5E, "ShapeSetHull", null, &.{ .{ .SHAPEID, "shape" }, .{ .GEOMID, "geometryId" } }),
    op(0x5F, "ShapeSetMesh", null, &.{ .{ .SHAPEID, "shape" }, .{ .GEOMID, "geometryId" }, .{ .VEC3, "scale" } }),
    op(0x90, "CreateParallelJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .PARALLELJOINTDEF, "def" } }),
    op(0x91, "CreateDistanceJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .DISTANCEJOINTDEF, "def" } }),
    op(0x92, "CreateFilterJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .FILTERJOINTDEF, "def" } }),
    op(0x93, "CreateMotorJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .MOTORJOINTDEF, "def" } }),
    op(0x94, "CreatePrismaticJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .PRISMATICJOINTDEF, "def" } }),
    op(0x95, "CreateRevoluteJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .REVOLUTEJOINTDEF, "def" } }),
    op(0x96, "CreateSphericalJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .SPHERICALJOINTDEF, "def" } }),
    op(0x97, "CreateWeldJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .WELDJOINTDEF, "def" } }),
    op(0x98, "CreateWheelJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .WHEELJOINTDEF, "def" } }),
    op(0x99, "DestroyJoint", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "wakeAttached" } }),
    op(0x9A, "JointSetLocalFrameA", null, &.{ .{ .JOINTID, "joint" }, .{ .TRANSFORM, "localFrame" } }),
    op(0x9B, "JointSetLocalFrameB", null, &.{ .{ .JOINTID, "joint" }, .{ .TRANSFORM, "localFrame" } }),
    op(0x9C, "JointSetCollideConnected", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "shouldCollide" } }),
    op(0x9D, "JointWakeBodies", null, &.{.{ .JOINTID, "joint" }}),
    op(0x9E, "JointSetConstraintTuning", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" }, .{ .F32, "dampingRatio" } }),
    op(0x9F, "JointSetForceThreshold", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "threshold" } }),
    op(0xA0, "JointSetTorqueThreshold", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "threshold" } }),
    op(0xA1, "ParallelJointSetSpringHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xA2, "ParallelJointSetSpringDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xA3, "ParallelJointSetMaxTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "maxTorque" } }),
    op(0xA4, "DistanceJointSetLength", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "length" } }),
    op(0xA5, "DistanceJointEnableSpring", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableSpring" } }),
    op(0xA6, "DistanceJointSetSpringForceRange", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "lowerForce" }, .{ .F32, "upperForce" } }),
    op(0xA7, "DistanceJointSetSpringHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xA8, "DistanceJointSetSpringDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xA9, "DistanceJointEnableLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableLimit" } }),
    op(0xAA, "DistanceJointSetLengthRange", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "minLength" }, .{ .F32, "maxLength" } }),
    op(0xAB, "DistanceJointEnableMotor", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableMotor" } }),
    op(0xAC, "DistanceJointSetMotorSpeed", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "motorSpeed" } }),
    op(0xAD, "DistanceJointSetMaxMotorForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "force" } }),
    op(0xAE, "MotorJointSetLinearVelocity", null, &.{ .{ .JOINTID, "joint" }, .{ .VEC3, "velocity" } }),
    op(0xAF, "MotorJointSetAngularVelocity", null, &.{ .{ .JOINTID, "joint" }, .{ .VEC3, "velocity" } }),
    op(0xB0, "MotorJointSetMaxVelocityForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "maxForce" } }),
    op(0xB1, "MotorJointSetMaxVelocityTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "maxTorque" } }),
    op(0xB2, "MotorJointSetLinearHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xB3, "MotorJointSetLinearDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "damping" } }),
    op(0xB4, "MotorJointSetAngularHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xB5, "MotorJointSetAngularDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "damping" } }),
    op(0xB6, "MotorJointSetMaxSpringForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "maxForce" } }),
    op(0xB7, "MotorJointSetMaxSpringTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "maxTorque" } }),
    op(0xB8, "PrismaticJointEnableSpring", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableSpring" } }),
    op(0xB9, "PrismaticJointSetSpringHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xBA, "PrismaticJointSetSpringDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xBB, "PrismaticJointSetTargetTranslation", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "translation" } }),
    op(0xBC, "PrismaticJointEnableLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableLimit" } }),
    op(0xBD, "PrismaticJointSetLimits", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "lower" }, .{ .F32, "upper" } }),
    op(0xBE, "PrismaticJointEnableMotor", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableMotor" } }),
    op(0xBF, "PrismaticJointSetMotorSpeed", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "motorSpeed" } }),
    op(0xC0, "PrismaticJointSetMaxMotorForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "force" } }),
    op(0xC1, "RevoluteJointEnableSpring", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableSpring" } }),
    op(0xC2, "RevoluteJointSetSpringHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xC3, "RevoluteJointSetSpringDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xC4, "RevoluteJointSetTargetAngle", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "angle" } }),
    op(0xC5, "RevoluteJointEnableLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableLimit" } }),
    op(0xC6, "RevoluteJointSetLimits", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "lower" }, .{ .F32, "upper" } }),
    op(0xC7, "RevoluteJointEnableMotor", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableMotor" } }),
    op(0xC8, "RevoluteJointSetMotorSpeed", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "motorSpeed" } }),
    op(0xC9, "RevoluteJointSetMaxMotorTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "torque" } }),
    op(0xCA, "SphericalJointEnableConeLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableLimit" } }),
    op(0xCB, "SphericalJointSetConeLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "angleRadians" } }),
    op(0xCC, "SphericalJointEnableTwistLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableLimit" } }),
    op(0xCD, "SphericalJointSetTwistLimits", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "lower" }, .{ .F32, "upper" } }),
    op(0xCE, "SphericalJointEnableSpring", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableSpring" } }),
    op(0xCF, "SphericalJointSetSpringHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xD0, "SphericalJointSetSpringDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xD1, "SphericalJointSetTargetRotation", null, &.{ .{ .JOINTID, "joint" }, .{ .QUAT, "targetRotation" } }),
    op(0xD2, "SphericalJointEnableMotor", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "enableMotor" } }),
    op(0xD3, "SphericalJointSetMotorVelocity", null, &.{ .{ .JOINTID, "joint" }, .{ .VEC3, "motorVelocity" } }),
    op(0xD4, "SphericalJointSetMaxMotorTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "torque" } }),
    op(0xD5, "WeldJointSetLinearHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xD6, "WeldJointSetLinearDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xD7, "WeldJointSetAngularHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xD8, "WeldJointSetAngularDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xD9, "WheelJointEnableSuspension", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "flag" } }),
    op(0xDA, "WheelJointSetSuspensionHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xDB, "WheelJointSetSuspensionDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xDC, "WheelJointEnableSuspensionLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "flag" } }),
    op(0xDD, "WheelJointSetSuspensionLimits", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "lower" }, .{ .F32, "upper" } }),
    op(0xDE, "WheelJointEnableSpinMotor", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "flag" } }),
    op(0xDF, "WheelJointSetSpinMotorSpeed", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "speed" } }),
    op(0xE0, "WheelJointSetMaxSpinTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "torque" } }),
    op(0xE1, "WheelJointEnableSteering", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "flag" } }),
    op(0xE2, "WheelJointSetSteeringHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0xE3, "WheelJointSetSteeringDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0xE4, "WheelJointSetMaxSteeringTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "torque" } }),
    op(0xE5, "WheelJointEnableSteeringLimit", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "flag" } }),
    op(0xE6, "WheelJointSetSteeringLimits", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "lower" }, .{ .F32, "upper" } }),
    op(0xE7, "WheelJointSetTargetSteeringAngle", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "radians" } }),
    op(0x81, "CreateMoverJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .MOVERJOINTDEF, "def" } }),
    op(0x82, "MoverJointSetLinearVelocity", null, &.{ .{ .JOINTID, "joint" }, .{ .VEC3, "velocity" } }),
    op(0x83, "MoverJointSetMaxVelocityForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "maxForce" } }),
    op(0x84, "CreatePogoJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .POGOJOINTDEF, "def" } }),
    op(0x85, "PogoJointSetRestLength", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "length" } }),
    op(0x86, "PogoJointSetSpringHertz", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "hertz" } }),
    op(0x87, "PogoJointSetSpringDampingRatio", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "dampingRatio" } }),
    op(0x88, "PogoJointSetMaxTensionForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "force" } }),
    op(0x89, "PogoJointSetMaxCompressionForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "force" } }),
    op(0x8A, "PogoJointSetNormal", null, &.{ .{ .JOINTID, "joint" }, .{ .VEC3, "normal" } }),
    op(0x8B, "CreateMotionLockJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .MOTIONLOCKJOINTDEF, "def" } }),
    op(0x8C, "MotionLockJointEnableLinearLock", null, &.{ .{ .JOINTID, "joint" }, .{ .I32, "axis" }, .{ .BOOL, "flag" } }),
    op(0x8D, "MotionLockJointEnableAngularLock", null, &.{ .{ .JOINTID, "joint" }, .{ .BOOL, "flag" } }),
    op(0x8E, "CreateTireJoint", .JOINTID, &.{ .{ .WORLDID, "world" }, .{ .TIREJOINTDEF, "def" } }),
    op(0x8F, "TireJointSetContact", null, &.{ .{ .JOINTID, "joint" }, .{ .VEC3, "localPoint" }, .{ .VEC3, "normal" } }),
    op(0x71, "TireJointSetBrakeForce", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "force" } }),
    op(0x72, "RevoluteJointSetMaxSpringTorque", null, &.{ .{ .JOINTID, "joint" }, .{ .F32, "torque" } }),
    op(0xE8, "QueryOverlapAABB", null, &.{ .{ .WORLDID, "world" }, .{ .AABB, "aabb" }, .{ .QUERYFILTER, "filter" } }),
    op(0xE9, "QueryOverlapShape", null, &.{ .{ .WORLDID, "world" }, .{ .POSITION, "origin" }, .{ .SHAPEPROXY, "proxy" }, .{ .QUERYFILTER, "filter" } }),
    op(0xEA, "QueryCastRay", null, &.{ .{ .WORLDID, "world" }, .{ .POSITION, "origin" }, .{ .VEC3, "translation" }, .{ .QUERYFILTER, "filter" } }),
    op(0xEB, "QueryCastShape", null, &.{ .{ .WORLDID, "world" }, .{ .POSITION, "origin" }, .{ .SHAPEPROXY, "proxy" }, .{ .VEC3, "translation" }, .{ .QUERYFILTER, "filter" } }),
    op(0xEC, "QueryCastRayClosest", null, &.{ .{ .WORLDID, "world" }, .{ .POSITION, "origin" }, .{ .VEC3, "translation" }, .{ .QUERYFILTER, "filter" } }),
    op(0xED, "QueryCastMover", null, &.{ .{ .WORLDID, "world" }, .{ .POSITION, "origin" }, .{ .CAPSULE, "mover" }, .{ .VEC3, "translation" }, .{ .QUERYFILTER, "filter" } }),
    op(0xEE, "QueryCollideMover", null, &.{ .{ .WORLDID, "world" }, .{ .POSITION, "origin" }, .{ .CAPSULE, "mover" }, .{ .QUERYFILTER, "filter" } }),
    op(0xEF, "QueryTag", null, &.{.{ .U64, "key" }}),
    op(0xF1, "StateHash", null, &.{ .{ .WORLDID, "world" }, .{ .U64, "hash" } }),
    op(0xF2, "RecordingBounds", null, &.{.{ .AABB, "bounds" }}),
};

/// The op with this opcode, or null for an opcode this build does not know (replay skips it).
pub fn find(comptime code: u8) ?Op {
    @setEvalBranchQuota(100_000); // shared by the 256 calls an opcode switch makes
    for (list) |o| if (o.code == code) return o;
    return null;
}

comptime {
    @setEvalBranchQuota(100_000);
    for (list, 0..) |o, i| {
        if (o.code != @field(c, "b3_recOp" ++ o.name)) @compileError(o.name ++ ": opcode differs from recording_ops.inl");
        for (list[0..i]) |p| if (p.code == o.code) @compileError(o.name ++ " reuses the opcode of " ++ p.name);
        const info = @typeInfo(Args(o)).@"struct";
        if (info.field_names.len != o.args.len) @compileError(o.name ++ ": arg count differs from b3RecArgs_" ++ o.name);
        for (info.field_names, info.field_types, o.args) |name, T, a| {
            if (!std.mem.eql(u8, name, a[1]) or T != CType(a[0]))
                @compileError(o.name ++ "." ++ a[1] ++ ": differs from b3RecArgs_" ++ o.name);
        }
        if ((o.ret != null) != @hasDecl(c, "b3RecWriteRet_" ++ o.name)) @compileError(o.name ++ ": RET differs from recording_ops.inl");
    }
}
