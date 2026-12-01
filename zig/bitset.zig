//! Port of src/bitset.c. The inline bit operations stay in bitset.h for the C.
const base = @import("base.zig");
const c = base.c;
const BitSet = c.b3BitSet;

/// 64-bit blocks for `bits` bits, in usize as the C (no wrap near maxInt(u32)).
fn blocksFor(bits: u32) u32 {
    return @intCast((@as(usize, bits) + 63) / 64);
}

fn allocBlocks(count: u32) [*c]u64 {
    return @ptrCast(@alignCast(c.b3Alloc(@as(usize, count) * @sizeOf(u64))));
}

fn freeBlocks(bits: [*c]u64, count: u32) void {
    c.b3Free(bits, @as(usize, count) * @sizeOf(u64));
}

/// memset; b3Alloc(0) is NULL, which Zig will not slice.
fn zero(bits: [*c]u64, count: u32) void {
    if (count > 0) @memset(bits[0..count], 0);
}

pub export fn b3CreateBitSet(bitCapacity: u32) BitSet {
    const capacity = blocksFor(bitCapacity);
    const bits = allocBlocks(capacity);
    zero(bits, capacity);
    return .{ .bits = bits, .blockCapacity = capacity, .blockCount = 0 };
}

pub export fn b3DestroyBitSet(bitSet: *BitSet) void {
    freeBlocks(bitSet.bits, bitSet.blockCapacity);
    bitSet.* = .{ .bits = null, .blockCapacity = 0, .blockCount = 0 };
}

pub export fn b3SetBitCountAndClear(bitSet: *BitSet, bitCount: u32) void {
    const blockCount = blocksFor(bitCount);
    if (bitSet.blockCapacity < blockCount) {
        b3DestroyBitSet(bitSet);
        bitSet.* = b3CreateBitSet(bitCount + (bitCount >> 1));
    }
    bitSet.blockCount = blockCount;
    zero(bitSet.bits, blockCount);
}

pub export fn b3GrowBitSet(bitSet: *BitSet, blockCount: u32) void {
    base.assert(blockCount > bitSet.blockCount);
    if (blockCount > bitSet.blockCapacity) {
        const oldCapacity = bitSet.blockCapacity;
        bitSet.blockCapacity = blockCount + blockCount / 2;
        const newBits = allocBlocks(bitSet.blockCapacity);
        zero(newBits, bitSet.blockCapacity);
        base.assert(bitSet.bits != null);
        if (oldCapacity > 0) @memcpy(newBits[0..oldCapacity], bitSet.bits[0..oldCapacity]);
        freeBlocks(bitSet.bits, oldCapacity);
        bitSet.bits = newBits;
    }
    bitSet.blockCount = blockCount;
}

pub export fn b3InPlaceUnion(noalias setA: *BitSet, noalias setB: *const BitSet) void {
    base.assert(setA.blockCount == setB.blockCount);
    const n = setA.blockCount;
    if (n == 0) return;
    for (setA.bits[0..n], setB.bits[0..n]) |*a, b| a.* |= b;
}
