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
    .mesh = @import("mesh.zig"),
    .mesh_contact = @import("mesh_contact.zig"),
    .name_cache = @import("name_cache.zig"),
    .recording = @import("recording.zig"),
    .replay = @import("replay.zig"),
    .manifold = @import("manifold.zig"),
    .mover = @import("mover.zig"),
    .sphere = @import("sphere.zig"),
    .capsule = @import("capsule.zig"),
    .distance = @import("distance.zig"),
    .hull = @import("hull.zig"),
    .world_snapshot = @import("world_snapshot.zig"),
    .physics_world = @import("physics_world.zig"),
    .simd = @import("simd.zig"),
    .contact_solver = @import("contact_solver.zig"),
    .convex_manifold = @import("convex_manifold.zig"),
    .wide4 = @import("wide4.zig"),
    .wide8 = @import("wide8.zig"),
    .dynamic_tree = @import("dynamic_tree.zig"),
    .triangle_manifold = @import("triangle_manifold.zig"),
    .height_field = @import("height_field.zig"),
    .compound = @import("compound.zig"),
    .core = @import("core.zig"),
    .arena_allocator = @import("arena_allocator.zig"),
    .block_allocator = @import("block_allocator.zig"),
    .id_pool = @import("id_pool.zig"),
    .table = @import("table.zig"),
    .types = @import("types.zig"),
    .math_functions = @import("math_functions.zig"),
    .aabb = @import("aabb.zig"),
    .timer = @import("timer.zig"),
    .scheduler = @import("scheduler.zig"),
    .parallel_for = @import("parallel_for.zig"),
    .broad_phase = @import("broad_phase.zig"),
    .solver = @import("solver.zig"),
};

// A name in one list and not the other would drop a C file with no
// replacement, or link both: refuse to compile instead. On a target that
// ships the C (build.zig zigPorts) nothing here is analyzed, so no port's
// exports reach the archive.
comptime {
    if (build_options.zig_ports) {
        @setEvalBranchQuota(100_000); // ported x ports string compares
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
}

test {
    _ = @import("array.zig");
    _ = @import("verstable.zig");
}
