//! Port of src/wide4.c: contact_solver_wide.inl and convex_manifold_wide.inl at 4 lanes (SSE).
comptime {
    @import("wide.zig").exportAll(4);
}
