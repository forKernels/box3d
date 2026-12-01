//! What every port shares: the C headers as Zig, and B3_ASSERT.
const std = @import("std");
const build_options = @import("build_options");

/// zig/box3d_c.h translated: the C structs, constants, inline functions and
/// the externs of the C files not ported yet.
pub const c = @import("c");

/// B3_ASSERT. Compiled out like the C side's (NDEBUG) unless -Dassert=true.
pub inline fn assert(ok: bool) void {
    if (build_options.assert) std.debug.assert(ok);
}
