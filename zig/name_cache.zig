//! Port of src/name_cache.c.
const std = @import("std");
const base = @import("base.zig");
const array = @import("array.zig");
const verstable = @import("verstable.zig");
const c = base.c;

/// name id -> index into cache.entries
const NameMap = verstable.Map(u32, c_int, verstable.hashInteger, verstable.cmprInteger);

const fnv32_offset_basis: u32 = 0x811c9dc5;
const fnv32_prime: u32 = 0x01000193;

/// Designed to hash small strings while avoiding collisions for a 32-bit hash.
/// Note: changing this will break recordings.
pub export fn b3Hash32(data: ?*const anyopaque, length: usize) u32 {
    // Unsigned bytes: no sign extension.
    const p: [*c]const u8 = @ptrCast(data);

    // FNV-1a
    var h: u32 = fnv32_offset_basis;
    for (0..length) |i| {
        h ^= p[i];
        h *%= fnv32_prime;
    }

    // Murmur3 finalizer to help with short strings
    h ^= h >> 16;
    h *%= 0x85ebca6b;
    h ^= h >> 13;
    h *%= 0xc2b2ae35;
    h ^= h >> 16;
    return h;
}

fn mapOf(cache: *const c.b3NameCache) *NameMap.Table {
    return @ptrCast(@alignCast(cache.map.?));
}

pub export fn b3CreateNameCache() c.b3NameCache {
    var cache: c.b3NameCache = .{};
    array.create(&cache.entries);

    const map: *NameMap.Table = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(NameMap.Table)).?));
    NameMap.init(map);
    cache.map = map;
    return cache;
}

pub export fn b3DestroyNameCache(cache: *c.b3NameCache) void {
    const count: usize = @intCast(cache.entries.count);
    for (0..count) |i| {
        const entry = &cache.entries.data[i];
        c.b3Free(entry.name, @intCast(entry.length + 1));
    }

    array.destroy(&cache.entries);
    NameMap.cleanup(mapOf(cache));
    c.b3Free(cache.map, @sizeOf(NameMap.Table));
}

pub export fn b3AddName(cache: *c.b3NameCache, name: ?[*:0]const u8) u32 {
    const str = name orelse return c.B3_NULL_NAME;
    if (str[0] == 0) return c.B3_NULL_NAME;

    const length = std.mem.len(str);
    var id = b3Hash32(str, length);

    id = if (id == 0) 1 else id;

    const map = mapOf(cache);
    const itr = NameMap.get(map, id);
    if (!NameMap.isEnd(itr)) {
        if (c.strcmp(cache.entries.data[@intCast(itr.data.*.val)].name, str) != 0) {
            // Different name, same hash
            c.b3Log("Hash collision on %s", str);
        }
        return id;
    }

    const clone: [*]u8 = @ptrCast(c.b3Alloc(length + 1).?);
    @memcpy(clone[0 .. length + 1], str[0 .. length + 1]);
    const index = cache.entries.count;
    array.push(&cache.entries, .{ .hash = id, .name = clone, .length = @intCast(length) });

    _ = NameMap.insert(map, id, index);
    return id;
}

pub export fn b3FindName(cache: *const c.b3NameCache, id: u32) [*c]const u8 {
    const itr = NameMap.get(mapOf(cache), id);
    if (!NameMap.isEnd(itr)) {
        const entry = array.get(&cache.entries, itr.data.*.val);
        return entry.name;
    }

    return null;
}

/// Load a name from a recording. Name ownership is transferred.
pub export fn b3LoadName(cache: *c.b3NameCache, id: u32, name: ?[*]u8, length: c_int) void {
    const str = name orelse return;

    if (str[0] == 0 or id == c.B3_NULL_NAME) {
        c.b3Free(str, @intCast(length + 1));
        return;
    }

    const map = mapOf(cache);
    if (!NameMap.isEnd(NameMap.get(map, id))) {
        c.b3Free(str, @intCast(length + 1));
        return;
    }

    const index = cache.entries.count;
    array.push(&cache.entries, .{ .hash = id, .name = str, .length = length });
    _ = NameMap.insert(map, id, index);
}
