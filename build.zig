//! forKernels delivery build for this Box3D fork: one static archive per target,
//! prebuilt/<target>/libbox3d.a, that consumers (forSim) link instead of
//! compiling Box3D themselves. Upstream's CMake stays for samples and benchmarks.
//!
//!   zig build          -> prebuilt/<target>/libbox3d.a
//!   zig build test     -> upstream's unit tests, linked against that archive
const std = @import("std");

/// src/CMakeLists.txt BOX3D_SOURCE_FILES, .c only. A file upstream adds and
/// this list misses leaves its symbols out of the archive; `zig build test`
/// links the whole suite against the archive, so it fails there first.
const sources = [_][]const u8{
    "aabb.c",             "arena_allocator.c",   "bitset.c",          "block_allocator.c",
    "body.c",             "broad_phase.c",       "capsule.c",         "compound.c",
    "constraint_graph.c", "contact.c",           "contact_solver.c",  "convex_manifold.c",
    "core.c",             "distance.c",          "distance_joint.c",  "dynamic_tree.c",
    "height_field.c",     "hull.c",              "id_pool.c",         "island.c",
    "joint.c",            "manifold.c",          "math_functions.c",  "mesh.c",
    "mesh_contact.c",     "motion_lock_joint.c", "motor_joint.c",     "mover.c",
    "mover_joint.c",      "name_cache.c",        "parallel_for.c",    "parallel_joint.c",
    "physics_world.c",    "pogo_joint.c",        "prismatic_joint.c", "recording.c",
    "replay.c",           "revolute_joint.c",    "scheduler.c",       "sensor.c",
    "shape.c",            "simd.c",              "solver.c",          "solver_set.c",
    "sphere.c",           "spherical_joint.c",   "table.c",           "timer.c",
    "tire_joint.c",       "triangle_manifold.c", "types.c",           "weld_joint.c",
    "wheel_joint.c",      "wide4.c",             "wide8.c",           "world_snapshot.c",
};

const test_sources = [_][]const u8{
    "main.c",              "test_allocator.c",   "test_bitset.c",       "test_body.c",
    "test_body_query.c",   "test_broad_phase.c", "test_collision.c",    "test_compound.c",
    "test_container.c",    "test_coupling.c",    "test_determinism.c",  "test_distance.c",
    "test_dynamic_tree.c", "test_hash.c",        "test_height_field.c", "test_hull.c",
    "test_id.c",           "test_joint.c",       "test_large_world.c",  "test_manifold.c",
    "test_math.c",         "test_mesh.c",        "test_mover.c",        "test_name_cache.c",
    "test_recording.c",    "test_restitution.c", "test_sat.c",          "test_shape.c",
    "test_step.c",         "test_table.c",       "test_vehicle.c",      "test_world.c",
};

const shared_sources = [_][]const u8{
    "benchmarks.c", "determinism.c",    "ghost_collisions.c", "ghost_oracle.c", "human.c",
    "mesh_drop.c",  "overflow_color.c", "sat_benchmark.c",    "stability.c",    "utils.c",
    "wagon.c",
};

/// -fno-stack-protector is a LINKABILITY requirement: stack-protected C emits
/// `.refptr.__stack_chk_guard`, which lld-link (MSVC-ABI consumers) rejects.
/// -ffp-contract=off is upstream's (CMakeLists.txt): no FMA fusion, or the
/// cross-platform determinism hashes in test_determinism.c do not hold.
const lib_flags = [_][]const u8{ "-std=c17", "-DNDEBUG", "-fno-stack-protector", "-ffp-contract=off" };
/// Tests build with the archive's own flags, so the suite exercises the bytes
/// that ship: NDEBUG drops upstream's debug-only hooks on both sides.
const test_flags = lib_flags;

/// The forKernels target directory names (forSim's getTargetName).
fn targetName(t: std.Target) []const u8 {
    return switch (t.os.tag) {
        .macos => "macos",
        .linux => if (t.cpu.arch == .aarch64) "thor" else "linX86",
        .windows => "winX86",
        else => @tagName(t.os.tag),
    };
}

pub fn build(b: *std.Build) void {
    // x86 floor x86-64-v3, as the rest of the fleet: a native build on an
    // AVX-512 dev box SIGILLs on consumer CPUs without it. -Dcpu overrides.
    const target = b.standardTargetOptions(.{
        .default_target = if (b.graph.host.result.cpu.arch == .x86_64)
            .{ .cpu_model = .{ .explicit = &std.Target.x86.cpu.x86_64_v3 } }
        else
            .{},
    });
    const optimize = b.option(std.builtin.OptimizeMode, "optimize", "Default ReleaseSafe") orelse
        std.builtin.OptimizeMode.ReleaseSafe;

    const lib = b.addLibrary(.{
        .linkage = .static,
        .name = "box3d",
        .root_module = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true }),
    });
    lib.root_module.addIncludePath(b.path("include"));
    lib.root_module.addIncludePath(b.path("src"));
    lib.root_module.addCSourceFiles(.{ .root = b.path("src"), .files = &sources, .flags = &lib_flags });

    // zig-out/../prebuilt/<target>/libbox3d.a
    const dir = b.fmt("../prebuilt/{s}", .{targetName(target.result)});
    b.getInstallStep().dependOn(&b.addInstallFileWithDir(lib.getEmittedBin(), .{ .custom = dir }, "libbox3d.a").step);

    const t = b.addExecutable(.{
        .name = "box3d-test",
        .root_module = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true }),
    });
    for ([_][]const u8{ "include", "src", "shared", "test" }) |p| t.root_module.addIncludePath(b.path(p));
    t.root_module.addCSourceFiles(.{ .root = b.path("test"), .files = &test_sources, .flags = &test_flags });
    t.root_module.addCSourceFiles(.{ .root = b.path("shared"), .files = &shared_sources, .flags = &test_flags });
    t.root_module.linkLibrary(lib);
    const run = b.addRunArtifact(t);
    run.setCwd(b.path("test"));
    b.step("test", "Upstream's unit tests against the delivered archive").dependOn(&run.step);
}
