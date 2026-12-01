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

/// The Zig port, strangler style: each name is a src/<name>.c that
/// zig/<name>.zig replaces with the same C ABI (export fn / export var under
/// the C names), sharing the C struct layouts through translate-c of
/// zig/box3d_c.h. A port lands only with `zig build test` green: upstream's
/// suite, determinism hashes included. zig/root.zig imports each one and
/// refuses to compile if the two lists differ.
const ported = [_][]const u8{
    "bitset",
    "weld_joint",
    "parallel_joint",
    "mover_joint",
    "pogo_joint",
    "motor_joint",
    "motion_lock_joint",
    "tire_joint",
    "distance_joint",
    "revolute_joint",
    "prismatic_joint",
    "spherical_joint",
    "wheel_joint",
    "joint",
    "mesh",
    "mesh_contact",
    "name_cache",
    "recording",
    "replay",
    "manifold",
    "mover",
    "sphere",
    "capsule",
    "distance",
    "hull",
    "world_snapshot",
    "physics_world",
    "simd",
    "contact_solver",
    "convex_manifold",
    "wide4",
    "wide8",
    "dynamic_tree",
    "triangle_manifold",
    "height_field",
    "compound",
    "core",
    "arena_allocator",
    "block_allocator",
    "id_pool",
    "table",
    "types",
    "math_functions",
    "aabb",
    "timer",
    "scheduler",
    "parallel_for",
    "broad_phase",
    "solver",
};

/// x86_64 outside Windows (the SysV ABI: linX86, Intel macOS) ships the C.
/// Zig 0.17.0 mis-lowers a callconv(.c) fn returning a struct by sret with 3+
/// by-value {f32,f32,f32} args there: on linux in every release mode, on macos
/// in Debug too (LLVM "Do not know how to widen this operator's operand", a
/// #dbg_declare verifier error, or "Invalid record"). Windows x64, aarch64 and
/// Zig 0.16 are fine.
/// shortcut: whole target on C, drop this once a Zig release builds the ports there.
fn zigPorts(t: std.Target) bool {
    return !(t.cpu.arch == .x86_64 and t.os.tag != .windows);
}

fn isPorted(c_file: []const u8, zig_ports: bool) bool {
    if (!zig_ports) return false;
    for (ported) |p| {
        if (c_file.len == p.len + 2 and std.mem.startsWith(u8, c_file, p)) return true;
    }
    return false;
}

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

    // The C headers as Zig: the ports read and write the very structs the
    // remaining C files use. Same defines as the C side (NDEBUG).
    const c_h = b.addTranslateC(.{
        .root_source_file = b.path("zig/box3d_c.h"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    c_h.addIncludePath(b.path("include"));
    c_h.addIncludePath(b.path("src"));
    c_h.defineCMacro("NDEBUG", null);
    // translate-c prints float literals in inline bodies with six decimals
    // (b3Atan2's 0.024840285f -> 0.02484); put the headers' exact text back.
    const exact = b.addRunArtifact(b.addExecutable(.{
        .name = "exact_floats",
        .root_module = b.createModule(.{ .root_source_file = b.path("zig/tools/exact_floats.zig"), .target = b.graph.host }),
    }));
    exact.addFileArg(c_h.getOutput());
    const c_zig = exact.addOutputFileArg("box3d_c.zig");
    exact.addDirectoryArg(b.path("include/box3d"));
    exact.addDirectoryArg(b.path("src"));
    const c_mod = b.createModule(.{ .root_source_file = c_zig, .target = target, .optimize = optimize, .link_libc = true });
    const zig_ports = zigPorts(target.result);
    const options = b.addOptions();
    options.addOption([]const []const u8, "ported", &ported);
    options.addOption(bool, "zig_ports", zig_ports);
    // B3_ASSERT is compiled out of the C (NDEBUG); -Dassert=true turns it on in the Zig.
    options.addOption(bool, "assert", b.option(bool, "assert", "Check B3_ASSERT in the Zig ports") orelse false);

    const root: std.Build.Module.CreateOptions = .{
        .root_source_file = b.path("zig/root.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
        // Same linkability rule as lib_flags' -fno-stack-protector.
        .stack_protector = false,
        .imports = &.{
            .{ .name = "c", .module = c_mod },
            .{ .name = "build_options", .module = options.createModule() },
        },
    };
    const lib = b.addLibrary(.{ .linkage = .static, .name = "box3d", .root_module = b.createModule(root) });
    // The ports' own tests: the library's module plus test-only C oracles, kept out of the archive.
    const zig_test = b.addTest(.{ .name = "box3d-zig-test", .root_module = b.createModule(root) });
    zig_test.root_module.addCSourceFile(.{ .file = b.path("zig/verstable_ref.c"), .flags = &lib_flags });
    var c_files: std.ArrayList([]const u8) = .empty;
    for (sources) |s| if (!isPorted(s, zig_ports)) c_files.append(b.allocator, s) catch @panic("OOM");
    for ([_]*std.Build.Module{ lib.root_module, zig_test.root_module }) |m| {
        m.addIncludePath(b.path("include"));
        m.addIncludePath(b.path("src"));
        m.addCSourceFiles(.{ .root = b.path("src"), .files = c_files.items, .flags = &lib_flags });
    }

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
    const test_step = b.step("test", "Upstream's unit tests against the delivered archive, and the Zig ports' own");
    test_step.dependOn(&run.step);
    // Where the archive is all C there are no ports for these tests to cover.
    if (zig_ports) test_step.dependOn(&b.addRunArtifact(zig_test).step);
}
