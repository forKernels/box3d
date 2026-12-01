//! Port of src/table.c: the open-addressing pair set. B3_DEBUG's probe
//! counter is compiled out of the C (NDEBUG), so it is not here.
const std = @import("std");
const base = @import("base.zig");
const c = base.c;

const SetItem = c.b3SetItem;

comptime {
    if (2 * c.B3_SHAPE_POWER + c.B3_CHILD_POWER != 64) @compileError("compound power");
    if (!(c.B3_CHILD_POWER > 8)) @compileError("compound child power");
}

fn itemBytes(capacity: u32) usize {
    return @as(usize, capacity) * @sizeOf(SetItem);
}

fn allocItems(capacity: u32) [*c]SetItem {
    const items: [*c]SetItem = @ptrCast(@alignCast(c.b3Alloc(itemBytes(capacity))));
    @memset(items[0..capacity], std.mem.zeroes(SetItem));
    return items;
}

pub export fn b3CreateSet(capacity: i32) c.b3HashSet {
    var set: c.b3HashSet = .{};

    // Capacity must be a power of 2
    if (capacity > 16) {
        set.capacity = @intCast(c.b3RoundUpPowerOf2(capacity));
    } else {
        set.capacity = 16;
    }

    set.count = 0;
    set.items = allocItems(set.capacity);

    return set;
}

pub export fn b3DestroySet(set: *c.b3HashSet) void {
    c.b3Free(set.items, itemBytes(set.capacity));
    set.items = null;
    set.count = 0;
    set.capacity = 0;
}

pub export fn b3ClearSet(set: *c.b3HashSet) void {
    set.count = 0;
    @memset(set.items[0..set.capacity], std.mem.zeroes(SetItem));
}

/// Linear probe from the hash's slot to the key or the first empty slot.
fn findSlot(set: *const c.b3HashSet, key: u64, hash: u32) u32 {
    const capacity = set.capacity;
    var index = hash & (capacity - 1);
    const items = set.items;
    while (items[index].hash != 0 and items[index].key != key) {
        index = (index + 1) & (capacity - 1);
    }

    return index;
}

fn addKeyHaveCapacity(set: *c.b3HashSet, key: u64, hash: u32) void {
    const index = findSlot(set, key, hash);
    const items = set.items;
    base.assert(items[index].hash == 0);

    items[index].key = key;
    items[index].hash = hash;
    set.count += 1;
}

fn growTable(set: *c.b3HashSet) void {
    const oldCount = set.count;

    const oldCapacity = set.capacity;
    const oldItems = set.items;

    set.count = 0;
    // Capacity must be a power of 2
    set.capacity = 2 * oldCapacity;
    set.items = allocItems(set.capacity);

    // Transfer items into new array
    for (oldItems[0..oldCapacity]) |item| {
        if (item.hash == 0) {
            // this item was empty
            continue;
        }

        addKeyHaveCapacity(set, item.key, item.hash);
    }

    base.assert(set.count == oldCount);

    c.b3Free(oldItems, itemBytes(oldCapacity));
}

pub export fn b3ContainsKey(set: *const c.b3HashSet, key: u64) bool {
    // key of zero is a sentinel
    base.assert(key != 0);
    const hash = c.b3KeyHash(key);
    const index = findSlot(set, key, hash);
    return set.items[index].key == key;
}

/// The caller already has the hash, which lets a batch prefetch the slots before probing them.
pub export fn b3ContainsHashedKey(set: *const c.b3HashSet, key: u64, hash: u32) bool {
    base.assert(key != 0);
    base.assert(hash == c.b3KeyHash(key));
    const index = findSlot(set, key, hash);
    return set.items[index].key == key;
}

pub export fn b3GetHashSetBytes(set: *c.b3HashSet) c_int {
    return @intCast(set.capacity * @sizeOf(SetItem));
}

/// Returns true if key was already in set.
pub export fn b3AddKey(set: *c.b3HashSet, key: u64) bool {
    // key of zero is a sentinel
    base.assert(key != 0);

    const hash = c.b3KeyHash(key);
    base.assert(hash != 0);

    const index = findSlot(set, key, hash);
    if (set.items[index].hash != 0) {
        // Already in set
        base.assert(set.items[index].hash == hash and set.items[index].key == key);
        return true;
    }

    if (2 * set.count >= set.capacity) {
        growTable(set);
    }

    addKeyHaveCapacity(set, key, hash);
    return false;
}

/// Returns true if the key was found.
/// See https://en.wikipedia.org/wiki/Open_addressing
pub export fn b3RemoveKey(set: *c.b3HashSet, key: u64) bool {
    const hash = c.b3KeyHash(key);
    var i = findSlot(set, key, hash);
    const items = set.items;
    if (items[i].hash == 0) {
        // Not in set
        return false;
    }

    // Mark item i as unoccupied
    items[i].key = 0;
    items[i].hash = 0;

    base.assert(set.count > 0);
    set.count -= 1;

    // Attempt to fill item i
    var j = i;
    const capacity = set.capacity;
    while (true) {
        j = (j + 1) & (capacity - 1);
        if (items[j].hash == 0) {
            break;
        }

        // k is the first item for the hash of j
        const k = items[j].hash & (capacity - 1);

        // determine if k lies cyclically in (i,j]
        // i <= j: | i..k..j |
        // i > j: |.k..j  i....| or |....j     i..k.|
        if (i <= j) {
            if (i < k and k <= j) {
                continue;
            }
        } else {
            if (i < k or k <= j) {
                continue;
            }
        }

        // Move j into i
        items[i] = items[j];

        // Mark item j as unoccupied
        items[j].key = 0;
        items[j].hash = 0;

        i = j;
    }

    return true;
}

/// Declared in bitset.h; defined here in the C because table.c includes ctz.h.
pub export fn b3CountSetBits(bitSet: *c.b3BitSet) c_int {
    var popCount: c_int = 0;
    const blockCount = bitSet.blockCount;
    for (bitSet.bits[0..blockCount]) |block| {
        // b3PopCount64: ctz.h's static inline translates to an extern with no definition.
        popCount += @popCount(block);
    }

    return popCount;
}
