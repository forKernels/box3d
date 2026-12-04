//! Port of src/block_allocator.c.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

fn allocBlock(elementSize: c_int) [*c]u8 {
    return @ptrCast(c.b3Alloc(@intCast(c.B3_BLOCK_SIZE * elementSize)));
}

pub export fn b3CreateBlockAllocator(requestedElementSize: c_int, initialCount: c_int) c.b3BlockAllocator {
    base.assert(requestedElementSize >= @as(c_int, @sizeOf(?*anyopaque)));

    // The free list stores a pointer inside each element, so the stride must keep every element aligned.
    // Blocks come from b3Alloc, so a stride that is a multiple of B3_BLOCK_ALIGNMENT aligns all elements.
    const elementSize = ((requestedElementSize - 1) | (c.B3_BLOCK_ALIGNMENT - 1)) + 1;

    var allocator: c.b3BlockAllocator = .{};

    array.create(&allocator.blocks);
    allocator.elementSize = elementSize;
    allocator.freeList = null;
    allocator.nextIndex = 0;
    allocator.allocationCount = 0;

    if (initialCount > 0) {
        const count = (initialCount + c.B3_BLOCK_SIZE - 1) >> c.B3_BLOCK_EXPONENT;
        array.resize(&allocator.blocks, count);

        for (0..@intCast(allocator.blocks.count)) |i| {
            allocator.blocks.data[i].memory = allocBlock(elementSize);
        }
    }

    return allocator;
}

pub export fn b3DestroyBlockAllocator(allocator: *c.b3BlockAllocator) void {
    for (0..@intCast(allocator.blocks.count)) |i| {
        c.b3Free(allocator.blocks.data[i].memory, @intCast(c.B3_BLOCK_SIZE * allocator.elementSize));
    }

    array.destroy(&allocator.blocks);
}

pub export fn b3AllocateElement(allocator: *c.b3BlockAllocator) ?*anyopaque {
    allocator.allocationCount += 1;

    // Pop from free list first
    if (allocator.freeList) |element| {
        allocator.freeList = @as(*?*anyopaque, @ptrCast(@alignCast(element))).*;
        return element;
    }

    const index = allocator.nextIndex;
    allocator.nextIndex += 1;

    const requiredBlockCount = (index >> c.B3_BLOCK_EXPONENT) + 1;

    if (requiredBlockCount > allocator.blocks.count) {
        const oldCount: usize = @intCast(allocator.blocks.count);
        array.resize(&allocator.blocks, requiredBlockCount);

        for (oldCount..@intCast(requiredBlockCount)) |i| {
            allocator.blocks.data[i].memory = allocBlock(allocator.elementSize);
        }
    }

    const blockIndex: usize = @intCast(index >> c.B3_BLOCK_EXPONENT);
    const blockOffset = index & (c.B3_BLOCK_SIZE - 1);

    return allocator.blocks.data[blockIndex].memory + @as(usize, @intCast(blockOffset * allocator.elementSize));
}

pub export fn b3FreeElement(allocator: *c.b3BlockAllocator, element: ?*anyopaque) void {
    base.assert(element != null);
    base.assert(allocator.allocationCount > 0);
    base.assert((@intFromPtr(element) & (c.B3_BLOCK_ALIGNMENT - 1)) == 0);

    allocator.allocationCount -= 1;

    // Push onto free list
    @as(*?*anyopaque, @ptrCast(@alignCast(element.?))).* = allocator.freeList;
    allocator.freeList = element;
}
