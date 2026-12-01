//! The Zig half of libbox3d.a. Each import replaces one src/<name>.c; build.zig's
//! `ported` list drops those C files from the archive.
const std = @import("std");
const build_options = @import("build_options");

// No Zig alternate signal stack: std's 256 KB threadlocal would land in the
// static TLS of every thread of every process that links Box3D.
pub const std_options: std.Options = .{ .signal_stack_size = null };

const ports = .{
    .bitset = @import("bitset.zig"),
    .dynamic_tree = @import("dynamic_tree.zig"),
    .triangle_manifold = @import("triangle_manifold.zig"),
    .height_field = @import("height_field.zig"),
    .name_cache = @import("name_cache.zig"),
    .compound = @import("compound.zig"),
    .mesh = @import("mesh.zig"),
    .mesh_contact = @import("mesh_contact.zig"),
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
    _ = @import("verstable.zig");
}
