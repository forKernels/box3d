//! container.h's b3Array macros as functions over any translated
//! b3DynamicArray_T (extern struct { data: [*c]T, count: c_int, capacity: c_int }).
//! Same growth policies as each macro: callers see the same capacities, so the
//! same allocation sizes reach b3GrowAlloc / b3Free and b3GetByteCount.
const std = @import("std");
const base = @import("base.zig");
const c = base.c;

fn Elem(comptime A: type) type {
    return std.meta.Child(@FieldType(A, "data"));
}

/// capacity * sizeof(T) as the C int the macros compute.
fn bytes(comptime T: type, n: c_int) c_int {
    return @intCast(@as(usize, @intCast(n)) * @sizeOf(T));
}

/// data as a non-null many-pointer; callers index only below count, so it is allocated.
fn items(a: anytype) [*]Elem(@TypeOf(a.*)) {
    return @ptrCast(a.data);
}

fn grow(a: anytype, new_capacity: c_int) void {
    const T = Elem(@TypeOf(a.*));
    a.data = @ptrCast(@alignCast(c.b3GrowAlloc(@ptrCast(a.data), bytes(T, a.capacity), bytes(T, new_capacity))));
    a.capacity = new_capacity;
}

pub fn create(a: anytype) void {
    a.* = .{ .data = null, .count = 0, .capacity = 0 };
}

pub fn createN(a: anytype, n: c_int) void {
    const T = Elem(@TypeOf(a.*));
    a.data = if (n > 0) @ptrCast(@alignCast(c.b3GrowAlloc(null, 0, bytes(T, n)))) else null;
    a.count = 0;
    a.capacity = n;
}

pub fn destroy(a: anytype) void {
    const T = Elem(@TypeOf(a.*));
    c.b3Free(@ptrCast(a.data), @as(usize, @intCast(a.capacity)) * @sizeOf(T));
    create(a);
}

pub fn reserve(a: anytype, n: c_int) void {
    if (a.capacity < n) grow(a, n);
}

pub fn resize(a: anytype, n: c_int) void {
    reserve(a, n);
    a.count = n;
}

pub fn push(a: anytype, value: Elem(@TypeOf(a.*))) void {
    if (a.count >= a.capacity) grow(a, if (a.capacity == 0) 8 else 2 * a.capacity);
    a.data[@intCast(a.count)] = value;
    a.count += 1;
}

pub fn get(a: anytype, index: c_int) *Elem(@TypeOf(a.*)) {
    base.assert(0 <= index and index < a.count);
    return &items(a)[@intCast(index)];
}

/// b3Array_Emplace (b3EmplaceHelper): first growth is 16, not Push's 8.
pub fn emplace(a: anytype) *Elem(@TypeOf(a.*)) {
    if (a.count >= a.capacity) grow(a, if (a.capacity == 0) 16 else 2 * a.capacity);
    a.count += 1;
    return &items(a)[@intCast(a.count - 1)];
}

pub fn addIndex(a: anytype) c_int {
    _ = emplace(a);
    return a.count - 1;
}

pub fn pop(a: anytype) Elem(@TypeOf(a.*)) {
    base.assert(0 < a.count);
    a.count -= 1;
    return a.data[@intCast(a.count)];
}

pub fn append(a: anytype, src: [*c]const Elem(@TypeOf(a.*)), n: c_int) void {
    if (a.count + n > a.capacity) {
        const req = a.count + n;
        grow(a, if (req > 2) req + (req >> 1) else 8);
    }
    if (n > 0) {
        const at: usize = @intCast(a.count);
        const len: usize = @intCast(n);
        @memcpy(a.data[at .. at + len], src[0..len]);
        a.count += n;
    }
}

/// Zeroes the whole allocation (capacity, not count).
pub fn memZero(a: anytype) void {
    if (a.capacity > 0) @memset(a.data[0..@intCast(a.capacity)], std.mem.zeroes(Elem(@TypeOf(a.*))));
}

/// Swap-remove. Returns the old last index (now out of bounds) when an element
/// moved into `index`, else B3_NULL_INDEX.
pub fn removeSwap(a: anytype, index: c_int) c_int {
    base.assert(0 <= index and index < a.count);
    a.count -= 1;
    if (index != a.count) {
        a.data[@intCast(index)] = a.data[@intCast(a.count)];
        return a.count;
    }
    return c.B3_NULL_INDEX;
}

pub fn clear(a: anytype) void {
    a.count = 0;
}

pub fn byteCount(a: anytype) c_int {
    return bytes(Elem(@TypeOf(a.*)), a.capacity);
}

test "growth policies match container.h" {
    var a: c.b3DynamicArray_int = .{};
    push(&a, 7);
    try std.testing.expectEqual(@as(c_int, 8), a.capacity);
    for (0..8) |i| push(&a, @intCast(i));
    try std.testing.expectEqual(@as(c_int, 16), a.capacity);
    try std.testing.expectEqual(@as(c_int, 9), a.count);
    try std.testing.expectEqual(@as(c_int, 8), removeSwap(&a, 0)); // last (7) moves to 0
    try std.testing.expectEqual(@as(c_int, 7), get(&a, 0).*);
    try std.testing.expectEqual(@as(c_int, c.B3_NULL_INDEX), removeSwap(&a, a.count - 1));
    try std.testing.expectEqual(@as(c_int, 5), pop(&a)); // index 6 after the two removes
    destroy(&a);

    var b: c.b3DynamicArray_int = .{};
    emplace(&b).* = 1;
    try std.testing.expectEqual(@as(c_int, 16), b.capacity);
    const src = [_]c_int{ 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
    append(&b, &src, 16); // req 17 -> 25
    try std.testing.expectEqual(@as(c_int, 25), b.capacity);
    try std.testing.expectEqual(@as(c_int, 16), b.data[16]);
    try std.testing.expectEqual(@as(c_int, 25 * 4), byteCount(&b));
    destroy(&b);
    try std.testing.expectEqual(@as(i64, 0), c.b3GetByteCount());
}
