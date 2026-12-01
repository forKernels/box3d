//! Port of src/wide8.c: contact_solver_wide.inl and convex_manifold_wide.inl at 8 lanes (AVX2).
//! Like the C, it exports nothing on targets without the width 8 path (B3_SIMD_HAS_WIDTH_8).
const has_width_8 = @import("simd.zig").has_width_8;

comptime {
    if (has_width_8) @import("wide.zig").exportAll(8);
}
