//! Port of src/core.c. BOX3D_PROFILE (Tracy) is not built, so its hooks are gone.
const std = @import("std");
const builtin = @import("builtin");
const base = @import("base.zig");
const c = base.c;

comptime {
    if (c.B3_MAX_MANIFOLD_POINTS < 4) @compileError("B3_MAX_MANIFOLD_POINTS must be at least 4");
}

// This allows the user to change the length units at runtime
var b3_lengthUnitsPerMeter: f32 = 1.0;

pub export fn b3SetLengthUnitsPerMeter(lengthUnits: f32) void {
    // B3_CHECK_INPUT
    if (!(c.b3IsValidFloat(lengthUnits) and lengthUnits > 0.0)) {
        c.b3Log("invalid input: %s in %s\n", "b3IsValidFloat( lengthUnits ) && lengthUnits > 0.0f", "b3SetLengthUnitsPerMeter");
        base.assert(false);
        return;
    }
    b3_lengthUnitsPerMeter = lengthUnits;
}

pub export fn b3GetLengthUnitsPerMeter() f32 {
    return b3_lengthUnitsPerMeter;
}

fn b3DefaultAssertFcn(condition: [*c]const u8, fileName: [*c]const u8, lineNumber: c_int) callconv(.c) c_int {
    _ = c.printf("BOX3D ASSERTION: %s, %s, line %d\n", condition, fileName, lineNumber);

    // return non-zero to break to debugger
    return 1;
}

pub export var b3AssertHandler: ?*const c.b3AssertFcn = b3DefaultAssertFcn;

pub export fn b3SetAssertFcn(assertFcn: ?*const c.b3AssertFcn) void {
    base.assert(assertFcn != null);
    b3AssertHandler = assertFcn;
}

// Built only where the C header declares it: !NDEBUG or B3_ENABLE_ASSERT.
comptime {
    if (!@hasDecl(c, "NDEBUG") or @hasDecl(c, "B3_ENABLE_ASSERT"))
        @export(&b3InternalAssert, .{ .name = "b3InternalAssert" });
}

fn b3InternalAssert(condition: [*c]const u8, fileName: [*c]const u8, lineNumber: c_int) callconv(.c) c_int {
    const result = b3AssertHandler.?(condition, fileName, lineNumber);
    if (result != 0) {
        // B3_BREAKPOINT: __debugbreak under MSVC, __builtin_trap under GCC/clang
        if (builtin.abi == .msvc) @breakpoint() else @trap();
    }
    return result;
}

fn b3DefaultLogFcn(message: [*c]const u8) callconv(.c) void {
    _ = c.printf("Box3D: %s\n", message);
}

pub export var b3LogHandler: ?*const c.b3LogFcn = b3DefaultLogFcn;

pub export fn b3SetLogFcn(logFcn: ?*const c.b3LogFcn) void {
    base.assert(logFcn != null);
    b3LogHandler = logFcn;
}

// b3Log is variadic. Zig 0.17 defines C-variadic functions through
// @cVaStart, but std.builtin.VaList is a @compileError ("disabled due to
// miscompilations") with LLVM on x86_64-windows and on aarch64 outside
// Darwin/Windows. There b3Log is a naked trampoline that does what the C
// compiler's va_start does: spill the argument registers and hand
// vsnprintf the va_list. Elsewhere it is an ordinary Zig variadic export.
const VaStart = enum { builtin_va, win64, aapcs64 };
const va_start: VaStart = switch (builtin.cpu.arch) {
    .x86_64 => if (builtin.os.tag == .windows) .win64 else .builtin_va,
    .aarch64 => if (builtin.os.tag.isDarwin() or builtin.os.tag == .windows) .builtin_va else .aapcs64,
    else => .builtin_va,
};

/// The AAPCS64 va_list (32 bytes, passed by reference to a callee's copy).
const VaListAapcs64 = extern struct {
    stack: *anyopaque,
    gr_top: *anyopaque,
    vr_top: *anyopaque,
    gr_offs: c_int,
    vr_offs: c_int,
};

/// How a va_list reaches vsnprintf.
const VaArg = switch (va_start) {
    .win64 => [*]u8, // char*, at the first variadic argument's 8-byte slot
    .aapcs64 => *VaListAapcs64,
    // An array type in the SysV ABI (passed as a pointer), char* elsewhere.
    .builtin_va => if (@typeInfo(std.builtin.VaList) == .pointer) std.builtin.VaList else *std.builtin.VaList,
};

// Declared here, not through base.c: translate-c types its va_list as std.builtin.VaList.
extern "c" fn vsnprintf(noalias buffer: [*]u8, size: usize, noalias format: [*c]const u8, args: VaArg) c_int;

fn b3LogV(format: [*c]const u8, args: VaArg) callconv(.c) void {
    var buffer: [512]u8 = undefined;
    _ = vsnprintf(&buffer, buffer.len, format, args);
    b3LogHandler.?(&buffer);
}

fn b3LogVariadic(format: [*c]const u8, ...) callconv(.c) void {
    var args = @cVaStart();
    b3LogV(format, if (@typeInfo(std.builtin.VaList) == .pointer) args else &args);
    @cVaEnd(&args);
}

/// Win64: variadic arguments travel as non-variadic ones (floats copied into
/// the integer registers too). Spill rcx/rdx/r8/r9 into the caller's home
/// area, which the stack arguments follow, and pass &home[1] as the va_list.
fn b3LogWin64() callconv(.naked) void {
    asm volatile (
        \\ movq %%rcx, 8(%%rsp)
        \\ movq %%rdx, 16(%%rsp)
        \\ movq %%r8, 24(%%rsp)
        \\ movq %%r9, 32(%%rsp)
        \\ leaq 16(%%rsp), %%rdx
        \\ subq $40, %%rsp
        \\ callq %[logV:P]
        \\ addq $40, %%rsp
        \\ retq
        :
        : [logV] "X" (&b3LogV),
    );
}

/// AAPCS64 (Linux): save x0-x7 and q0-q7, build the va_list over them and the
/// incoming stack arguments; format (x0) is the one named GP argument.
///   sp+0 fp,lr | sp+16 x0..x7 (gr_top sp+80) | sp+80 q0..q7 (vr_top sp+208)
///   sp+208 va_list | stack arguments at sp+256
fn b3LogAapcs64() callconv(.naked) void {
    asm volatile (
        \\ stp x29, x30, [sp, #-256]!
        \\ mov x29, sp
        \\ stp x0, x1, [sp, #16]
        \\ stp x2, x3, [sp, #32]
        \\ stp x4, x5, [sp, #48]
        \\ stp x6, x7, [sp, #64]
        \\ stp q0, q1, [sp, #80]
        \\ stp q2, q3, [sp, #112]
        \\ stp q4, q5, [sp, #144]
        \\ stp q6, q7, [sp, #176]
        \\ add x9, sp, #256
        \\ str x9, [sp, #208]
        \\ add x9, sp, #80
        \\ str x9, [sp, #216]
        \\ add x9, sp, #208
        \\ str x9, [sp, #224]
        \\ mov w9, #-56
        \\ str w9, [sp, #232]
        \\ mov w9, #-128
        \\ str w9, [sp, #236]
        \\ add x1, sp, #208
        \\ bl %[logV]
        \\ ldp x29, x30, [sp], #256
        \\ ret
        :
        : [logV] "X" (&b3LogV),
    );
}

comptime {
    switch (va_start) {
        .win64 => @export(&b3LogWin64, .{ .name = "b3Log" }),
        .aapcs64 => @export(&b3LogAapcs64, .{ .name = "b3Log" }),
        .builtin_va => @export(&b3LogVariadic, .{ .name = "b3Log" }),
    }
}

pub export fn b3GetVersion() c.b3Version {
    return .{ .major = 0, .minor = 2, .revision = 0 };
}

pub export fn b3IsDoublePrecision() bool {
    return @hasDecl(c, "BOX3D_DOUBLE_PRECISION");
}

pub export fn b3GetMaxManifoldPoints() c_int {
    return c.B3_MAX_MANIFOLD_POINTS;
}

var b3_allocFcn: ?*const c.b3AllocFcn = null;
var b3_freeFcn: ?*const c.b3FreeFcn = null;

var b3_byteCount = std.atomic.Value(i64).init(0);

pub export fn b3SetAllocator(allocFcn: ?*const c.b3AllocFcn, freeFcn: ?*const c.b3FreeFcn) void {
    b3_allocFcn = allocFcn;
    b3_freeFcn = freeFcn;
}

/// ((size - 1) | (B3_ALIGNMENT - 1)) + 1, for size > 0.
fn alignedSizeOf(size: usize) usize {
    return ((size - 1) | (c.B3_ALIGNMENT - 1)) + 1;
}

pub export fn b3Alloc(size: usize) ?*anyopaque {
    if (size == 0) {
        return null;
    }

    // The C adds (int)size: truncated to 32 bits, then sign extended.
    _ = b3_byteCount.fetchAdd(@as(c_int, @bitCast(@as(u32, @truncate(size)))), .seq_cst);

    // Allocation must be a multiple of B3_ALIGNMENT (required by spec).
    // https://en.cppreference.com/w/c/memory/aligned_alloc
    const alignedSize = alignedSizeOf(size);

    if (b3_allocFcn) |allocFcn| {
        const ptr = allocFcn(alignedSize, c.B3_ALIGNMENT);

        base.assert(ptr != null);
        base.assert((@intFromPtr(ptr) & (c.B3_ALIGNMENT - 1)) == 0);

        return ptr;
    }

    const ptr: ?*anyopaque = if (builtin.os.tag == .windows)
        c._aligned_malloc(alignedSize, c.B3_ALIGNMENT)
    else if (builtin.abi.isAndroid()) blk: {
        var p: ?*anyopaque = null;
        if (c.posix_memalign(&p, c.B3_ALIGNMENT, alignedSize) != 0) {
            // allocation failed, exit the application
            c.exit(c.EXIT_FAILURE);
        }
        break :blk p;
    } else c.aligned_alloc(c.B3_ALIGNMENT, alignedSize);

    base.assert(ptr != null);
    base.assert((@intFromPtr(ptr) & (c.B3_ALIGNMENT - 1)) == 0);

    return ptr;
}

pub export fn b3Free(mem: ?*anyopaque, size: usize) void {
    if (mem == null) {
        return;
    }

    if (b3_freeFcn) |freeFcn| {
        const alignedSize = if (size > 0) alignedSizeOf(size) else 0;
        freeFcn(mem, alignedSize);
    } else if (builtin.os.tag == .windows) {
        c._aligned_free(mem);
    } else {
        c.free(mem);
    }

    // -(int64_t)size
    _ = b3_byteCount.fetchAdd(0 -% @as(i64, @bitCast(@as(u64, size))), .seq_cst);
}

pub export fn b3GrowAlloc(oldMem: ?*anyopaque, oldSize: c_int, newSize: c_int) ?*anyopaque {
    base.assert(newSize > oldSize);
    const newMem = b3Alloc(@intCast(newSize));
    if (oldSize > 0) {
        const n: usize = @intCast(oldSize);
        @memcpy(@as([*]u8, @ptrCast(newMem.?))[0..n], @as([*]const u8, @ptrCast(oldMem.?))[0..n]);
        b3Free(oldMem, n);
    }
    return newMem;
}

pub export fn b3GrowAllocZeroed(oldMem: ?*anyopaque, oldSize: c_int, newSize: c_int) ?*anyopaque {
    const newMem = b3GrowAlloc(oldMem, oldSize, newSize);
    const n: usize = @intCast(newSize - oldSize);
    if (n > 0) @memset((@as([*]u8, @ptrCast(newMem.?)) + @as(usize, @intCast(oldSize)))[0..n], 0);
    return newMem;
}

pub export fn b3GetByteCount() i64 {
    return b3_byteCount.load(.seq_cst);
}

pub export fn b3AllocZero(size: usize) ?*anyopaque {
    const mem = b3Alloc(size);
    if (mem) |m| {
        @memset(@as([*]u8, @ptrCast(m))[0..size], 0);
    }
    return mem;
}

// Not used. Keeping around in case I need this.
pub export fn b3StrCpy(dst: [*c]u8, size: c_int, src: [*c]const u8) void {
    base.assert(size > 0);

    const n: usize = @intCast(size);
    if (src != null) {
        if (builtin.abi == .msvc) {
            _ = c.strncpy_s(dst, n, src, n - 1);
        } else {
            _ = c.strncpy(dst, src, n - 1);
            dst[n - 1] = 0;
        }
    } else {
        @memset(dst[0..n], 0);
    }
}

pub export fn b3Hash64NonZero(bytes: [*c]const u8, n: c_int) u64 {
    if (n <= 0) {
        return 1;
    }

    const h = rapidhash(bytes[0..@intCast(n)]);
    return if (h == 0) 1 else h;
}

// rapidhash.h (Nicolas De Carli, MIT) as core.c configures it: RAPIDHASH_COMPACT,
// RAPIDHASH_FAST, seed 0. Every platform branch of the header computes the same
// value (exact 128-bit product, little-endian reads), so one Zig version.

const rapid_secret = [8]u64{
    0x2d358dccaa6c78a5,
    0x8bb84b93962eacc9,
    0x4b33a62ed433d4a3,
    0x4d5a2da51de1aa47,
    0xa0761d6478bd642f,
    0xe7037ed1a0b428db,
    0x90ed1765281c388c,
    0xaaaaaaaaaaaaaaaa,
};

/// 64x64 -> 128 multiply: A gets the low half, B the high half.
fn rapidMum(a: *u64, b: *u64) void {
    const r = @as(u128, a.*) * b.*;
    a.* = @truncate(r);
    b.* = @truncate(r >> 64);
}

fn rapidMix(a_in: u64, b_in: u64) u64 {
    var a = a_in;
    var b = b_in;
    rapidMum(&a, &b);
    return a ^ b;
}

fn rapidRead64(p: []const u8) u64 {
    return std.mem.readInt(u64, p[0..8], .little);
}

fn rapidRead32(p: []const u8) u64 {
    return std.mem.readInt(u32, p[0..4], .little);
}

fn rapidhash(key: []const u8) u64 {
    const secret = &rapid_secret;
    const len = key.len;
    // p = key + off. The tail reads land at p + i - 16, which may sit before p
    // after the 112-byte loop, so keep the offset rather than reslicing.
    var off: usize = 0;
    var seed: u64 = 0;
    seed ^= rapidMix(seed ^ secret[2], secret[1]);
    var a: u64 = 0;
    var b: u64 = 0;
    var i: usize = len;
    if (len <= 16) {
        if (len >= 4) {
            seed ^= len;
            if (len >= 8) {
                a = rapidRead64(key);
                b = rapidRead64(key[len - 8 ..]);
            } else {
                a = rapidRead32(key);
                b = rapidRead32(key[len - 4 ..]);
            }
        } else if (len > 0) {
            a = (@as(u64, key[0]) << 45) | key[len - 1];
            b = key[len >> 1];
        } else {
            a = 0;
            b = 0;
        }
    } else {
        if (len > 112) {
            var see1 = seed;
            var see2 = seed;
            var see3 = seed;
            var see4 = seed;
            var see5 = seed;
            var see6 = seed;
            while (true) {
                seed = rapidMix(rapidRead64(key[off..]) ^ secret[0], rapidRead64(key[off + 8 ..]) ^ seed);
                see1 = rapidMix(rapidRead64(key[off + 16 ..]) ^ secret[1], rapidRead64(key[off + 24 ..]) ^ see1);
                see2 = rapidMix(rapidRead64(key[off + 32 ..]) ^ secret[2], rapidRead64(key[off + 40 ..]) ^ see2);
                see3 = rapidMix(rapidRead64(key[off + 48 ..]) ^ secret[3], rapidRead64(key[off + 56 ..]) ^ see3);
                see4 = rapidMix(rapidRead64(key[off + 64 ..]) ^ secret[4], rapidRead64(key[off + 72 ..]) ^ see4);
                see5 = rapidMix(rapidRead64(key[off + 80 ..]) ^ secret[5], rapidRead64(key[off + 88 ..]) ^ see5);
                see6 = rapidMix(rapidRead64(key[off + 96 ..]) ^ secret[6], rapidRead64(key[off + 104 ..]) ^ see6);
                off += 112;
                i -= 112;
                if (!(i > 112)) break;
            }
            seed ^= see1;
            see2 ^= see3;
            see4 ^= see5;
            seed ^= see6;
            see2 ^= see4;
            seed ^= see2;
        }
        if (i > 16) {
            seed = rapidMix(rapidRead64(key[off..]) ^ secret[2], rapidRead64(key[off + 8 ..]) ^ seed);
            if (i > 32) {
                seed = rapidMix(rapidRead64(key[off + 16 ..]) ^ secret[2], rapidRead64(key[off + 24 ..]) ^ seed);
                if (i > 48) {
                    seed = rapidMix(rapidRead64(key[off + 32 ..]) ^ secret[1], rapidRead64(key[off + 40 ..]) ^ seed);
                    if (i > 64) {
                        seed = rapidMix(rapidRead64(key[off + 48 ..]) ^ secret[1], rapidRead64(key[off + 56 ..]) ^ seed);
                        if (i > 80) {
                            seed = rapidMix(rapidRead64(key[off + 64 ..]) ^ secret[2], rapidRead64(key[off + 72 ..]) ^ seed);
                            if (i > 96) {
                                seed = rapidMix(rapidRead64(key[off + 80 ..]) ^ secret[1], rapidRead64(key[off + 88 ..]) ^ seed);
                            }
                        }
                    }
                }
            }
        }
        a = rapidRead64(key[off + i - 16 ..]) ^ i;
        b = rapidRead64(key[off + i - 8 ..]);
    }
    a ^= secret[1];
    b ^= seed;
    rapidMum(&a, &b);
    return rapidMix(a ^ secret[7], b ^ secret[1] ^ i);
}

var test_log: [512]u8 = undefined;

fn testLogFcn(message: [*c]const u8) callconv(.c) void {
    const s = std.mem.span(message);
    @memcpy(test_log[0 .. s.len + 1], message[0 .. s.len + 1]);
}

test "b3Log formats every argument class through the C variadic ABI" {
    const saved = b3LogHandler;
    defer b3LogHandler = saved;
    b3SetLogFcn(testLogFcn);
    // More arguments than registers, doubles among them, so stack slots and
    // the float path are both read.
    c.b3Log("%d %s %.3f %d %lld %.1f %d %d %d %s %.2f %u", @as(c_int, -7), @as([*:0]const u8, "two"), @as(f64, 3.25), @as(c_int, 4), @as(c_longlong, 1) << 40, @as(f64, -6.5), @as(c_int, 7), @as(c_int, 8), @as(c_int, 9), @as([*:0]const u8, "ten"), @as(f64, 11.25), @as(c_uint, 12));
    try std.testing.expectEqualStrings("-7 two 3.250 4 1099511627776 -6.5 7 8 9 ten 11.25 12", std.mem.span(@as([*:0]const u8, @ptrCast(&test_log))));
}

test "rapidhash matches the C header at each length class" {
    var data: [300]u8 = undefined;
    for (&data, 0..) |*d, k| d.* = @truncate(k *% 131 +% 7);
    // From rapidhash.h compiled as C (zig cc) over the same bytes.
    const lens = [_]usize{ 1, 3, 4, 7, 8, 16, 17, 33, 49, 65, 81, 97, 112, 113, 224, 225, 300 };
    const expected = [_]u64{
        0x5c2caf7d68f06d3e, 0x453968562b8692e9, 0xcfa4da2476b6636e, 0x891cac4198e0c8cd, 0x7b06ccf26409e9bc,
        0x2a7a372c383b6b27, 0xf5896810dccb51a4, 0x169cdbdd63fdc35d, 0xae5197cdff50d851, 0x2c2352a8d74bbf9d,
        0xf7e29cbdfe7d69ee, 0x409e000b7b6da8fc, 0x710d7cc63a167a21, 0xff65b963a2eb6fdb, 0xb8e4f7c6687702a5,
        0xe19212860084855f, 0xd6230aa357b15ec9,
    };
    for (lens, expected) |len, want| try std.testing.expectEqual(want, rapidhash(data[0..len]));
}
