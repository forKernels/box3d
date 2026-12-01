//! The Zig half of libbox3d.a. Each import replaces one src/<name>.c; build.zig's
//! `ported` list drops those C files from the archive.
const std = @import("std");
const build_options = @import("build_options");

// No Zig alternate signal stack: std's 256 KB threadlocal would land in the
// static TLS of every thread of every process that links Box3D.
pub const std_options: std.Options = .{ .signal_stack_size = null };

const ports = .{
    .bitset = @import("bitset.zig"),
    .constraint_graph = @import("constraint_graph.zig"),
    .island = @import("island.zig"),
    .solver_set = @import("solver_set.zig"),
    .contact = @import("contact.zig"),
    .sensor = @import("sensor.zig"),
    .shape = @import("shape.zig"),
    .body = @import("body.zig"),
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
