//! exact_floats <translated.zig> <out.zig> <header dir>...
//!
//! Zig 0.17's translate-c renders a float literal inside a C function body with
//! six decimals: b3Atan2's 0.024840285f arrives as 0.02484, a different f32, so
//! every port calling c.b3Atan2 (or a header inline that calls it) drifted from
//! the C. Macros are rendered from their tokens and are already exact.
//!
//! This rewrites each rounded rendering back to the literal the headers wrote.
//! It fails rather than guess: a long literal whose rounded form is missing
//! from the translation, two literals rounding to the same text, a header that
//! writes the rounded text itself, or an exponent-form literal in a body.
const std = @import("std");

const Long = struct { exact: []const u8, rounded: []const u8 };

fn isNum(ch: u8) bool {
    return std.ascii.isDigit(ch) or ch == '.';
}

fn isIdent(ch: u8) bool {
    return std.ascii.isAlphanumeric(ch) or ch == '_';
}

/// C source with comments blanked and #define lines dropped (macros are exact).
fn code(a: std.mem.Allocator, src: []const u8) ![]u8 {
    var out: std.ArrayList(u8) = .empty;
    var i: usize = 0;
    var line_start = true;
    while (i < src.len) {
        if (line_start) {
            var j = i;
            while (j < src.len and (src[j] == ' ' or src[j] == '\t')) j += 1;
            if (std.mem.startsWith(u8, src[j..], "#")) {
                // skip the directive, with its backslash continuations
                while (i < src.len) : (i += 1) {
                    if (src[i] == '\n' and (i == 0 or src[i - 1] != '\\')) break;
                }
                continue;
            }
        }
        if (std.mem.startsWith(u8, src[i..], "//")) {
            while (i < src.len and src[i] != '\n') i += 1;
            continue;
        }
        if (std.mem.startsWith(u8, src[i..], "/*")) {
            const end = std.mem.indexOfPos(u8, src, i + 2, "*/") orelse src.len;
            i = @min(src.len, end + 2);
            try out.append(a, ' ');
            continue;
        }
        line_start = src[i] == '\n';
        try out.append(a, src[i]);
        i += 1;
    }
    return out.items;
}

/// translate-c's rendering: %f (6 decimals), trailing zeros trimmed, ".0" kept.
fn rounded(a: std.mem.Allocator, exact: []const u8) ![]const u8 {
    const v = try std.fmt.parseFloat(f64, exact);
    var s = try std.fmt.allocPrint(a, "{d:.6}", .{v});
    while (s.len > 0 and s[s.len - 1] == '0') s.len -= 1;
    if (s[s.len - 1] == '.') s = try std.fmt.allocPrint(a, "{s}0", .{s});
    return s;
}

/// Replace whole numeric tokens equal to `from`; returns the count.
fn replaceTokens(a: std.mem.Allocator, text: []const u8, from: []const u8, to: []const u8) !struct { []u8, usize } {
    var out: std.ArrayList(u8) = .empty;
    var n: usize = 0;
    var i: usize = 0;
    while (std.mem.indexOfPos(u8, text, i, from)) |at| {
        const end = at + from.len;
        const before_ok = at == 0 or !(isNum(text[at - 1]) or isIdent(text[at - 1]));
        const after_ok = end >= text.len or !(isNum(text[end]) or text[end] == 'e' or text[end] == 'E' or isIdent(text[end]));
        try out.appendSlice(a, text[i..at]);
        if (before_ok and after_ok) {
            try out.appendSlice(a, to);
            n += 1;
        } else try out.appendSlice(a, from);
        i = end;
    }
    try out.appendSlice(a, text[i..]);
    return .{ out.items, n };
}

pub fn main(init: std.process.Init) !void {
    const a = init.arena.allocator();
    const io = init.io;
    const args = try init.minimal.args.toSlice(a);
    if (args.len < 4) {
        std.debug.print("usage: exact_floats <translated.zig> <out.zig> <header dir>...\n", .{});
        std.process.exit(2);
    }
    const cwd = std.Io.Dir.cwd();
    var text: []u8 = try cwd.readFileAlloc(io, args[1], a, .limited(256 << 20));

    var longs: std.ArrayList(Long) = .empty;
    var all_tokens: std.StringHashMapUnmanaged(void) = .empty;
    for (args[3..]) |dir_path| {
        var dir = try cwd.openDir(io, dir_path, .{ .iterate = true });
        defer dir.close(io);
        var it = dir.iterate();
        while (try it.next(io)) |entry| {
            if (entry.kind != .file or !std.mem.endsWith(u8, entry.name, ".h")) continue;
            const raw = try dir.readFileAlloc(io, entry.name, a, .limited(64 << 20));
            // Every literal token, #defines included, for the ambiguity check.
            const body = try code(a, raw);
            for ([_][]const u8{ raw, body }, 0..) |src, pass| {
                var i: usize = 0;
                while (i < src.len) : (i += 1) {
                    if (!std.ascii.isDigit(src[i]) or (i > 0 and (isIdent(src[i - 1]) or src[i - 1] == '.'))) continue;
                    var j = i;
                    while (j < src.len and isNum(src[j])) j += 1;
                    const tok = src[i..j];
                    const dot = std.mem.indexOfScalar(u8, tok, '.') orelse {
                        i = j;
                        continue;
                    };
                    const has_exp = j < src.len and (src[j] == 'e' or src[j] == 'E');
                    if (pass == 0) {
                        try all_tokens.put(a, tok, {});
                    } else if (has_exp) {
                        std.debug.print("exact_floats: {s}: exponent literal {s}e... in a function body; extend this tool\n", .{ entry.name, tok });
                        std.process.exit(1);
                    } else if (tok.len - dot - 1 > 6) {
                        try longs.append(a, .{ .exact = tok, .rounded = try rounded(a, tok) });
                    }
                    i = j;
                }
            }
        }
    }

    var done: std.StringHashMapUnmanaged([]const u8) = .empty;
    for (longs.items) |l| {
        if (done.get(l.rounded)) |prev| {
            if (std.mem.eql(u8, prev, l.exact)) continue;
            std.debug.print("exact_floats: {s} and {s} both render as {s}\n", .{ prev, l.exact, l.rounded });
            std.process.exit(1);
        }
        if (all_tokens.contains(l.rounded)) {
            std.debug.print("exact_floats: a header writes {s} itself, so its rendering of {s} is ambiguous\n", .{ l.rounded, l.exact });
            std.process.exit(1);
        }
        const r = try replaceTokens(a, text, l.rounded, l.exact);
        if (r[1] == 0) {
            std.debug.print("exact_floats: {s} (rendered {s}) not found in the translation\n", .{ l.exact, l.rounded });
            std.process.exit(1);
        }
        text = r[0];
        try done.put(a, l.rounded, l.exact);
    }
    try cwd.writeFile(io, .{ .sub_path = args[2], .data = text });
}
