//! The Zig half of libbox3d.a. Each import replaces one src/<name>.c; build.zig's
//! `ported` list drops those C files from the archive.
const std = @import("std");
const build_options = @import("build_options");

// No Zig alternate signal stack: std's 256 KB threadlocal would land in the
// static TLS of every thread of every process that links Box3D.
pub const std_options: std.Options = .{ .signal_stack_size = null };

const ports = .{
    .bitset = @import("bitset.zig"),
    .weld_joint = @import("weld_joint.zig"),
    .parallel_joint = @import("parallel_joint.zig"),
    .mover_joint = @import("mover_joint.zig"),
    .pogo_joint = @import("pogo_joint.zig"),
    .motor_joint = @import("motor_joint.zig"),
    .motion_lock_joint = @import("motion_lock_joint.zig"),
    .tire_joint = @import("tire_joint.zig"),
    .distance_joint = @import("distance_joint.zig"),
    .revolute_joint = @import("revolute_joint.zig"),
    .prismatic_joint = @import("prismatic_joint.zig"),
    .spherical_joint = @import("spherical_joint.zig"),
    .wheel_joint = @import("wheel_joint.zig"),
    .joint = @import("joint.zig"),
};

// A name in one list and not the other would drop a C file with no
// replacement, or link both: refuse to compile instead.
comptime {
    for (build_options.ported) |name| {
        if (!@hasField(@TypeOf(ports), name)) @compileError("build.zig ports " ++ name ++ " but zig/root.zig does not import it");
    }
    for (std.meta.fieldNames(@TypeOf(ports))) |name| {
        for (build_options.ported) |p| {
            if (std.mem.eql(u8, p, name)) break;
        } else @compileError("zig/root.zig imports " ++ name ++ " but build.zig does not port it");
        _ = @field(ports, name);
    }
}

test {
    _ = @import("array.zig");
}
