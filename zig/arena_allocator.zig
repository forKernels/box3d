//! Port of src/arena_allocator.c. b3Bump stays inline in arena_allocator.h.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

fn alloc(size: c_int) [*c]u8 {
    return @ptrCast(c.b3Alloc(@intCast(size)));
}

fn free(mem: ?*anyopaque, size: c_int) void {
    c.b3Free(mem, @intCast(size));
}

pub export fn b3CreateStack(capacity: c_int) c.b3Stack {
    base.assert(capacity >= 0);
    var stack: c.b3Stack = .{};
    stack.capacity = capacity;
    stack.memory = alloc(capacity);
    return stack;
}

pub export fn b3DestroyStack(stack: *c.b3Stack) void {
    free(stack.memory, stack.capacity);
}

pub export fn b3StackAlloc(stack: *c.b3Stack, size: c_int, name: [*c]const u8) ?*anyopaque {
    if (stack.entryCount == c.B3_MAX_STACK_ENTRIES) {
        base.assert(false);
        return null;
    }

    const alignedSize = ((size - 1) | (c.B3_ALIGNMENT - 1)) + 1;

    var entry: c.b3StackEntry = undefined;
    entry.size = alignedSize;
    entry.name = name;
    if (stack.index + alignedSize > stack.capacity) {
        // fall back to the heap (undesirable)
        entry.data = alloc(alignedSize);
        entry.usedMalloc = true;

        base.assert((@intFromPtr(entry.data) & (c.B3_ALIGNMENT - 1)) == 0);
    } else {
        entry.data = stack.memory + @as(usize, @intCast(stack.index));
        entry.usedMalloc = false;
        stack.index += alignedSize;

        base.assert((@intFromPtr(entry.data) & (c.B3_ALIGNMENT - 1)) == 0);
    }

    stack.allocation += alignedSize;
    if (stack.allocation > stack.maxAllocation) {
        stack.maxAllocation = stack.allocation;
    }

    stack.entries[@intCast(stack.entryCount)] = entry;
    stack.entryCount += 1;
    return entry.data;
}

pub export fn b3StackFree(stack: *c.b3Stack, mem: ?*anyopaque) void {
    const entryCount = stack.entryCount;
    base.assert(entryCount > 0);
    const entry = &stack.entries[@intCast(entryCount - 1)];
    base.assert(mem == @as(?*anyopaque, entry.data));
    if (entry.usedMalloc) {
        free(mem, entry.size);
    } else {
        stack.index -= entry.size;
    }
    stack.allocation -= entry.size;
    stack.entryCount -= 1;
}

pub export fn b3GrowStack(stack: *c.b3Stack) void {
    // Stack must not be in use
    base.assert(stack.allocation == 0);

    if (stack.maxAllocation > stack.capacity) {
        free(stack.memory, stack.capacity);
        stack.capacity = stack.maxAllocation + @divTrunc(stack.maxAllocation, 2);
        stack.memory = alloc(stack.capacity);
    }
}

pub export fn b3GetStackCapacity(stack: *c.b3Stack) c_int {
    return stack.capacity;
}

pub export fn b3GetStackAllocation(stack: *c.b3Stack) c_int {
    return stack.allocation;
}

pub export fn b3GetMaxStackAllocation(stack: *c.b3Stack) c_int {
    return stack.maxAllocation;
}

pub export fn b3CreateArena(capacity: c_int) c.b3Arena {
    const capacity8 = if (capacity > 8) capacity else 8;
    const shared: *c.b3ArenaSharedState = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(c.b3ArenaSharedState)).?));
    shared.* = .{};

    return .{
        .memory = alloc(capacity8),
        .capacity = capacity8,
        .index = 0,
        .shared = shared,
    };
}

/// Frees this step's overflow blocks; the C loops this twice.
fn freeOverflows(shared: *c.b3ArenaSharedState) void {
    const count: usize = @intCast(shared.overflows.count);
    for (0..count) |i| {
        free(shared.overflows.data[i].data, shared.overflows.data[i].size);
    }
}

pub export fn b3DestroyArena(arena: *c.b3Arena) void {
    if (arena.shared != null) {
        const shared: *c.b3ArenaSharedState = arena.shared;
        freeOverflows(shared);
        array.destroy(&shared.overflows);
        c.b3Free(shared, @sizeOf(c.b3ArenaSharedState));
    }
    free(arena.memory, arena.capacity);
    arena.* = .{};
}

pub export fn b3ArenaOverflowAlloc(arena: *c.b3Arena, size: c_int) ?*anyopaque {
    const shared: *c.b3ArenaSharedState = arena.shared;
    const data = alloc(size);
    array.push(&shared.overflows, .{ .data = data, .size = size });
    shared.overflowBytes += size;
    return data;
}

pub export fn b3ArenaSync(arena: *c.b3Arena) void {
    const shared: *c.b3ArenaSharedState = arena.shared;

    freeOverflows(shared);
    array.clear(&shared.overflows);

    const demand = shared.maxIndex + shared.overflowBytes;
    if (demand > shared.peakDemand) {
        shared.peakDemand = demand;
    }
    if (demand > arena.capacity) {
        free(arena.memory, arena.capacity);
        const newCapacity = demand + @divTrunc(demand, 2);
        arena.memory = alloc(newCapacity);
        arena.capacity = newCapacity;
    }

    arena.index = 0;
    shared.maxIndex = 0;
    shared.overflowBytes = 0;
}

test "arena overflow is tracked and synced into capacity" {
    var arena = b3CreateArena(64);
    var copy = arena; // by value, as the solver passes it: shared state persists
    try std.testing.expect(c.b3Bump(&copy, 48) != null);
    _ = c.b3Bump(&copy, 48); // overflows to the heap
    try std.testing.expectEqual(@as(c_int, 48), arena.shared.*.overflowBytes);
    b3ArenaSync(&arena);
    try std.testing.expectEqual(@as(c_int, 96 + 48), arena.capacity); // demand 96, +50%
    try std.testing.expectEqual(@as(c_int, 96), arena.shared.*.peakDemand);
    b3DestroyArena(&arena);
    try std.testing.expectEqual(@as(i64, 0), c.b3GetByteCount());
}
