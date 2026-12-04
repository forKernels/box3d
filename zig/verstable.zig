//! src/verstable.h (Jackson Allan's Verstable) as one generic. Same memory
//! layout (buckets, padding, metadata, four excess metadata in one b3Alloc),
//! same 4-bit hash fragments, quadratic probing, eviction, displacement limit,
//! growth (MAX_LOAD 0.9, doubling from 8) and iteration order as each C
//! instantiation, so a map built here holds its keys in the same buckets.
//!
//! Box3D instantiates verstable.h only with KEY_TY + VAL_TY, b3Alloc/b3Free and
//! no CTX_TY or destructors; only that shape is ported.
//!
//!   const NameMap = verstable.Map(u32, c_int, verstable.hashInteger, verstable.cmprInteger);
//!
//! A HEADER_MODE map (hull.h's b3HullMap) already has its structs in base.c;
//! `MapOf(c.b3HullMap, c.b3HullMap_itr, ...)` works on those, and the API
//! functions are callconv(.c) so a port can @export them under the C names.
const std = @import("std");
const builtin = @import("builtin");
const base = @import("base.zig");
const c = base.c;

// A bucket's u16 metadatum: XXXXYZZZZZZZZZZZ, X a hash fragment, Y "this key
// begins its home bucket's chain", Z the quadratic displacement of the next
// key in the chain (all ones: end of chain, and the displacement limit).
const empty: u16 = 0x0000;
const hash_frag_mask: u16 = 0xF000;
const in_home_bucket_mask: u16 = 0x0800;
const displacement_mask: u16 = 0x07FF;

const min_nonzero_bucket_count: usize = 8; // Must be a power of two.
const max_load: f64 = 0.9;
const unknown_home_bucket = std.math.maxInt(usize); // SIZE_MAX

/// A zero-bucket table points its metadata here, so lookup and insert need no
/// zero-count check. Never written: an insert into it fails the load check.
const empty_placeholder_metadatum: u16 = empty;

/// The highest four bits, so keys that share a bucket (via the mask) have distinct fragments.
fn hashfrag(hash: u64) u16 {
    return @truncate((hash >> 48) & hash_frag_mask);
}

/// Visits every bucket when the count is a power of two (short of the displacement limit).
fn quadratic(displacement: u16) usize {
    const d: usize = displacement;
    return (d * d + d) / 2;
}

/// The first non-zero u16 of four read as one u64 (iteration scans four buckets at a time).
fn firstNonzeroU16(val: u64) usize {
    return switch (comptime builtin.cpu.arch.endian()) {
        .little => @ctz(val) / 16,
        .big => @clz(val) / 16,
    };
}

/// vt_hash_integer: fast-hash's mixer.
pub fn hashInteger(key: u64) u64 {
    var k = key;
    k ^= k >> 23;
    k *%= 0x2127599bf4325c37;
    k ^= k >> 47;
    return k;
}

/// vt_cmpr_integer.
pub fn cmprInteger(key_1: u64, key_2: u64) bool {
    return key_1 == key_2;
}

fn wymum(a: *u64, b: *u64) void {
    const r = @as(u128, a.*) * b.*;
    a.* = @truncate(r);
    b.* = @truncate(r >> 64);
}

fn wymix(a: u64, b: u64) u64 {
    var x = a;
    var y = b;
    wymum(&x, &y);
    return x ^ y;
}

fn wyr8(p: [*]const u8) u64 {
    return std.mem.readInt(u64, p[0..8], builtin.cpu.arch.endian());
}

fn wyr4(p: [*]const u8) u64 {
    return std.mem.readInt(u32, p[0..4], builtin.cpu.arch.endian());
}

fn wyr3(p: [*]const u8, k: usize) u64 {
    return (@as(u64, p[0]) << 16) | (@as(u64, p[k >> 1]) << 8) | p[k - 1];
}

/// vt_wyhash: Wyhash with the default seed and secret, in native byte order
/// and without the 32-bit path.
pub fn wyhash(key: [*]const u8, len: usize) u64 {
    var p = key;
    var seed: u64 = 0xca813bf4c7abf0a9;
    var a: u64 = 0;
    var b: u64 = 0;
    if (len <= 16) {
        if (len >= 4) {
            a = (wyr4(p) << 32) | wyr4(p + ((len >> 3) << 2));
            b = (wyr4(p + len - 4) << 32) | wyr4(p + len - 4 - ((len >> 3) << 2));
        } else if (len > 0) {
            a = wyr3(p, len);
        }
    } else {
        var i = len;
        if (i >= 48) {
            var see1 = seed;
            var see2 = seed;
            while (true) {
                seed = wymix(wyr8(p) ^ 0x8bb84b93962eacc9, wyr8(p + 8) ^ seed);
                see1 = wymix(wyr8(p + 16) ^ 0x4b33a62ed433d4a3, wyr8(p + 24) ^ see1);
                see2 = wymix(wyr8(p + 32) ^ 0x4d5a2da51de1aa47, wyr8(p + 40) ^ see2);
                p += 48;
                i -= 48;
                if (i < 48) break;
            }
            seed ^= see1 ^ see2;
        }

        while (i > 16) {
            seed = wymix(wyr8(p) ^ 0x8bb84b93962eacc9, wyr8(p + 8) ^ seed);
            i -= 16;
            p += 16;
        }

        a = wyr8(p + i - 16);
        b = wyr8(p + i - 8);
    }

    a ^= 0x8bb84b93962eacc9;
    b ^= seed;
    wymum(&a, &b);
    return wymix(a ^ 0x2d358dccaa6c78a5 ^ len, b ^ 0x8bb84b93962eacc9);
}

/// A map instantiated in a .c file (verstable.h's own structs, as translate-c
/// would render them). Integer keys widen to u64 for hashInteger as in C.
pub fn Map(comptime K: type, comptime V: type, comptime hashFn: anytype, comptime cmprFn: anytype) type {
    const Bucket = extern struct { key: K, val: V };
    const Itr = extern struct {
        data: [*c]Bucket,
        metadatum: [*c]u16,
        metadata_end: [*c]u16,
        home_bucket: usize,
    };
    const Table = extern struct {
        key_count: usize,
        buckets_mask: usize,
        buckets: [*c]Bucket,
        metadata: [*c]u16,
    };
    return MapOf(Table, Itr, hashFn, cmprFn);
}

/// The functions of one NAME over its Table (NAME) and Itr (NAME_itr) structs.
pub fn MapOf(comptime TableT: type, comptime ItrT: type, comptime hashFn: anytype, comptime cmprFn: anytype) type {
    return struct {
        pub const Table = TableT;
        pub const Itr = ItrT;
        pub const Bucket = @typeInfo(@FieldType(Table, "buckets")).pointer.child;
        const K = @FieldType(Bucket, "key");
        const V = @FieldType(Bucket, "val");

        const Slot = struct { bucket: usize, displacement: u16 };

        fn homeBucket(table: *const Table, hash: u64) usize {
            return @truncate(hash & table.buckets_mask);
        }

        fn placeholder() [*c]u16 {
            return @constCast(&empty_placeholder_metadatum);
        }

        fn endItr() Itr {
            return .{ .data = null, .metadatum = null, .metadata_end = null, .home_bucket = 0 };
        }

        /// metadata_end is the iteration stopper, the first of the four excess metadata.
        fn itrAt(table: *const Table, bucket: usize, home_bucket: usize) Itr {
            return .{
                .data = table.buckets + bucket,
                .metadatum = table.metadata + bucket,
                .metadata_end = table.metadata + table.buckets_mask + 1,
                .home_bucket = home_bucket,
            };
        }

        pub fn init(table: *Table) callconv(.c) void {
            table.key_count = 0;
            table.buckets_mask = 0;
            table.buckets = null;
            table.metadata = placeholder();
        }

        // One allocation: | buckets | pad | metadata | 4 excess |. The excess lets
        // iteration read four metadata at a time without running off the end.
        // Both assume a nonzero bucket count.

        /// Buckets array plus padding, in bytes (sizeof, not alignof, as the C).
        fn metadataOffset(table: *const Table) usize {
            return (((table.buckets_mask + 1) * @sizeOf(Bucket) + @sizeOf(u16) - 1) / @sizeOf(u16)) * @sizeOf(u16);
        }

        pub fn totalAllocSize(table: *const Table) usize {
            return metadataOffset(table) + (table.buckets_mask + 1 + 4) * @sizeOf(u16);
        }

        /// Points buckets and metadata into a fresh allocation for table's mask.
        fn allocate(table: *Table) bool {
            const allocation: [*]u8 = @ptrCast(c.b3Alloc(totalAllocSize(table)) orelse return false);
            table.buckets = @ptrCast(@alignCast(allocation));
            table.metadata = @ptrCast(@alignCast(allocation + metadataOffset(table)));
            return true;
        }

        fn free(table: *const Table) void {
            c.b3Free(@ptrCast(table.buckets), totalAllocSize(table));
        }

        pub fn initClone(table: *Table, source: *const Table) callconv(.c) bool {
            table.key_count = source.key_count;
            table.buckets_mask = source.buckets_mask;

            if (source.buckets_mask == 0) {
                table.metadata = placeholder();
                table.buckets = null;
                return true;
            }

            if (!allocate(table)) return false;
            const bytes = totalAllocSize(table);
            @memcpy(@as([*]u8, @ptrCast(table.buckets))[0..bytes], @as([*]const u8, @ptrCast(source.buckets))[0..bytes]);
            return true;
        }

        pub fn size(table: *const Table) callconv(.c) usize {
            return table.key_count;
        }

        /// A zero bucket count has mask zero, not count - 1: add (bool)mask, not one.
        pub fn bucketCount(table: *const Table) callconv(.c) usize {
            return table.buckets_mask + @intFromBool(table.buckets_mask != 0);
        }

        pub fn isEnd(itr: Itr) callconv(.c) bool {
            return itr.metadatum == itr.metadata_end;
        }

        fn overLoaded(table: *const Table) bool {
            return @as(f64, @floatFromInt(table.key_count + 1)) > @as(f64, @floatFromInt(bucketCount(table))) * max_load;
        }

        /// The earliest empty bucket, probing quadratically from an occupied
        /// home_bucket (deletions elsewhere may have freed one before the chain's
        /// end). Null past the displacement limit.
        fn findFirstEmpty(table: *const Table, home_bucket: usize) ?Slot {
            var displacement: u16 = 1;
            var linear_displacement: usize = 1;
            while (true) {
                const bucket = (home_bucket + linear_displacement) & table.buckets_mask;
                if (table.metadata[bucket] == empty) return .{ .bucket = bucket, .displacement = displacement };

                displacement += 1;
                if (displacement == displacement_mask) return null;

                linear_displacement += displacement;
            }
        }

        /// The key in home_bucket's chain after which to link a key at
        /// displacement_to_empty, keeping the chain ordered by displacement.
        fn findInsertLocationInChain(table: *const Table, home_bucket: usize, displacement_to_empty: u16) usize {
            var candidate = home_bucket;
            while (true) {
                const displacement = table.metadata[candidate] & displacement_mask;
                if (displacement > displacement_to_empty) return candidate;
                candidate = (home_bucket + quadratic(displacement)) & table.buckets_mask;
            }
        }

        /// Moves the key occupying `bucket`, which belongs to another chain, to
        /// that chain's earliest empty bucket so a new chain can start here.
        /// False if none lies within the displacement limit.
        fn evict(table: *Table, bucket: usize) bool {
            // Find the previous key in the chain.
            const home_bucket = homeBucket(table, hashFn(table.buckets[bucket].key));
            var prev = home_bucket;
            while (true) {
                const next_bucket = (home_bucket + quadratic(table.metadata[prev] & displacement_mask)) & table.buckets_mask;
                if (next_bucket == bucket) break;
                prev = next_bucket;
            }

            // Disconnect the key from the chain.
            table.metadata[prev] = (table.metadata[prev] & ~displacement_mask) | (table.metadata[bucket] & displacement_mask);

            const slot = findFirstEmpty(table, home_bucket) orelse return false;
            prev = findInsertLocationInChain(table, home_bucket, slot.displacement);

            // Move the key and value, and re-link from the new bucket.
            table.buckets[slot.bucket] = table.buckets[bucket];
            table.metadata[slot.bucket] = (table.metadata[bucket] & hash_frag_mask) | (table.metadata[prev] & displacement_mask);
            table.metadata[prev] = (table.metadata[prev] & ~displacement_mask) | slot.displacement;
            return true;
        }

        /// Case 1: the home bucket is empty or holds a key from another chain
        /// (evicted); the zero-bucket placeholder lands here and fails the load
        /// check. Case 2: a chain starts at home: unless `unique`, search it,
        /// then link into the earliest empty bucket. End iterator when the load
        /// factor or displacement limit refuses; the caller grows and retries.
        fn insertRaw(table: *Table, key: K, val: V, unique: bool, replace: bool) Itr {
            const hash: u64 = hashFn(key);
            const frag = hashfrag(hash);
            const home_bucket = homeBucket(table, hash);

            if ((table.metadata[home_bucket] & in_home_bucket_mask) == 0) {
                if (overLoaded(table) or (table.metadata[home_bucket] != empty and !evict(table, home_bucket)))
                    return endItr();

                table.buckets[home_bucket].key = key;
                table.buckets[home_bucket].val = val;
                table.metadata[home_bucket] = frag | in_home_bucket_mask | displacement_mask;
                table.key_count += 1;
                return itrAt(table, home_bucket, home_bucket);
            }

            if (!unique) {
                var bucket = home_bucket;
                while (true) {
                    if ((table.metadata[bucket] & hash_frag_mask) == frag and cmprFn(table.buckets[bucket].key, key)) {
                        if (replace) {
                            table.buckets[bucket].key = key;
                            table.buckets[bucket].val = val;
                        }
                        return itrAt(table, bucket, home_bucket);
                    }

                    const displacement = table.metadata[bucket] & displacement_mask;
                    if (displacement == displacement_mask) break;

                    bucket = (home_bucket + quadratic(displacement)) & table.buckets_mask;
                }
            }

            if (overLoaded(table)) return endItr();
            const slot = findFirstEmpty(table, home_bucket) orelse return endItr();

            const prev = findInsertLocationInChain(table, home_bucket, slot.displacement);
            table.buckets[slot.bucket].key = key;
            table.buckets[slot.bucket].val = val;
            table.metadata[slot.bucket] = frag | (table.metadata[prev] & displacement_mask);
            table.metadata[prev] = (table.metadata[prev] & ~displacement_mask) | slot.displacement;
            table.key_count += 1;
            return itrAt(table, slot.bucket, home_bucket);
        }

        /// Rebuilds at bucket_count (a power of two large enough for the load
        /// factor), doubling again if the displacement limit refuses a key.
        /// False only on allocation failure. Kept out of line as the C: it is rare.
        noinline fn rehash(table: *Table, initial_bucket_count: usize) bool {
            var bucket_count = initial_bucket_count;
            while (true) {
                var new_table: Table = .{ .key_count = 0, .buckets_mask = bucket_count - 1, .buckets = null, .metadata = null };
                if (!allocate(&new_table)) return false;

                @memset(new_table.metadata[0 .. bucket_count + 4], 0);
                // Iteration stopper: the first of the four excess metadata.
                new_table.metadata[bucket_count] = 0x01;

                for (0..bucketCount(table)) |bucket| {
                    if (table.metadata[bucket] != empty) {
                        const itr = insertRaw(&new_table, table.buckets[bucket].key, table.buckets[bucket].val, true, false);
                        if (isEnd(itr)) break;
                    }
                }

                if (new_table.key_count < table.key_count) {
                    free(&new_table);
                    bucket_count *= 2;
                    continue;
                }

                if (table.buckets_mask != 0) free(table);
                table.* = new_table;
                return true;
            }
        }

        fn grownBucketCount(table: *const Table) usize {
            return if (table.buckets_mask != 0) bucketCount(table) * 2 else min_nonzero_bucket_count;
        }

        /// Inserts or replaces. End iterator only on allocation failure.
        pub fn insert(table: *Table, key: K, val: V) callconv(.c) Itr {
            while (true) {
                const itr = insertRaw(table, key, val, false, true);
                if (!isEnd(itr) or !rehash(table, grownBucketCount(table))) return itr;
            }
        }

        /// As insert, but an existing key is kept and returned.
        pub fn getOrInsert(table: *Table, key: K, val: V) callconv(.c) Itr {
            while (true) {
                const itr = insertRaw(table, key, val, false, false);
                if (!isEnd(itr) or !rehash(table, grownBucketCount(table))) return itr;
            }
        }

        pub fn get(table: *const Table, key: K) callconv(.c) Itr {
            const hash: u64 = hashFn(key);
            const home_bucket = homeBucket(table, hash);

            // Empty or another chain's key: absent. Covers the zero-bucket placeholder.
            if ((table.metadata[home_bucket] & in_home_bucket_mask) == 0) return endItr();

            const frag = hashfrag(hash);
            var bucket = home_bucket;
            while (true) {
                if ((table.metadata[bucket] & hash_frag_mask) == frag and cmprFn(table.buckets[bucket].key, key))
                    return itrAt(table, bucket, home_bucket);

                const displacement = table.metadata[bucket] & displacement_mask;
                if (displacement == displacement_mask) return endItr();

                bucket = (home_bucket + quadratic(displacement)) & table.buckets_mask;
            }
        }

        /// Erasure always happens at the end of the key's chain: a key that is
        /// not last swaps with the last. True if an iteration should now call
        /// next (the bucket emptied, or took a key it already visited).
        pub fn eraseItrRaw(table: *Table, erased: Itr) callconv(.c) bool {
            var itr = erased;
            table.key_count -= 1;
            const itr_bucket = (@intFromPtr(itr.metadatum) - @intFromPtr(table.metadata)) / @sizeOf(u16);

            // Case 1: the only key in its chain.
            if ((table.metadata[itr_bucket] & in_home_bucket_mask) != 0 and
                (table.metadata[itr_bucket] & displacement_mask) == displacement_mask)
            {
                table.metadata[itr_bucket] = empty;
                return true;
            }

            // Cases 2 and 3 need the home bucket, which the iterator may not know.
            if (itr.home_bucket == unknown_home_bucket) {
                if ((table.metadata[itr_bucket] & in_home_bucket_mask) != 0)
                    itr.home_bucket = itr_bucket
                else
                    itr.home_bucket = homeBucket(table, hashFn(table.buckets[itr_bucket].key));
            }

            // Case 2: last of a multi-key chain. Unlink it from the penultimate key.
            if ((table.metadata[itr_bucket] & displacement_mask) == displacement_mask) {
                var bucket = itr.home_bucket;
                while (true) {
                    const displacement = table.metadata[bucket] & displacement_mask;
                    const next_bucket = (itr.home_bucket + quadratic(displacement)) & table.buckets_mask;
                    if (next_bucket == itr_bucket) {
                        table.metadata[bucket] |= displacement_mask;
                        table.metadata[itr_bucket] = empty;
                        return true;
                    }
                    bucket = next_bucket;
                }
            }

            // Case 3: not last. Move the chain's last key here and unlink its old bucket.
            var bucket = itr_bucket;
            while (true) {
                const prev = bucket;
                bucket = (itr.home_bucket + quadratic(table.metadata[bucket] & displacement_mask)) & table.buckets_mask;

                if ((table.metadata[bucket] & displacement_mask) == displacement_mask) {
                    table.buckets[itr_bucket] = table.buckets[bucket];
                    table.metadata[itr_bucket] = (table.metadata[itr_bucket] & ~hash_frag_mask) | (table.metadata[bucket] & hash_frag_mask);
                    table.metadata[prev] |= displacement_mask;
                    table.metadata[bucket] = empty;

                    // A key from before the iterator was already visited: advance.
                    return bucket <= itr_bucket;
                }
            }
        }

        /// NAME_erase_itr, static inline in the header: erase and step on.
        pub inline fn eraseItr(table: *Table, itr: Itr) Itr {
            if (eraseItrRaw(table, itr)) return next(itr);
            return itr;
        }

        pub fn erase(table: *Table, key: K) callconv(.c) bool {
            const itr = get(table, key);
            if (isEnd(itr)) return false;
            _ = eraseItrRaw(table, itr);
            return true;
        }

        /// To the first occupied bucket at or after itr, four metadata at a time.
        fn fastForward(itr: *Itr) void {
            while (true) {
                const metadata = @as(*align(1) const u64, @ptrCast(itr.metadatum)).*;
                if (metadata != 0) {
                    const offset = firstNonzeroU16(metadata);
                    itr.data += offset;
                    itr.metadatum += offset;
                    itr.home_bucket = unknown_home_bucket;
                    return;
                }
                itr.data += 4;
                itr.metadatum += 4;
            }
        }

        pub fn next(current: Itr) callconv(.c) Itr {
            var itr = current;
            itr.data += 1;
            itr.metadatum += 1;
            fastForward(&itr);
            return itr;
        }

        /// Power of two from 8 that holds `count` keys under the load factor; 0 for none.
        fn minBucketCountForSize(count: usize) usize {
            if (count == 0) return 0;
            var bucket_count = min_nonzero_bucket_count;
            while (@as(f64, @floatFromInt(count)) > @as(f64, @floatFromInt(bucket_count)) * max_load) bucket_count *= 2;
            return bucket_count;
        }

        pub fn reserve(table: *Table, count: usize) callconv(.c) bool {
            const bucket_count = minBucketCountForSize(count);
            if (bucket_count <= bucketCount(table)) return true;
            return rehash(table, bucket_count);
        }

        pub fn shrink(table: *Table) callconv(.c) bool {
            const bucket_count = minBucketCountForSize(table.key_count);
            if (bucket_count == bucketCount(table)) return true;

            if (bucket_count == 0) {
                free(table);
                table.buckets_mask = 0;
                table.metadata = placeholder();
                return true;
            }

            return rehash(table, bucket_count);
        }

        pub fn first(table: *const Table) callconv(.c) Itr {
            if (table.key_count == 0) return endItr();
            var itr: Itr = .{
                .data = table.buckets,
                .metadatum = table.metadata,
                .metadata_end = table.metadata + table.buckets_mask + 1,
                .home_bucket = unknown_home_bucket,
            };
            fastForward(&itr);
            return itr;
        }

        pub fn clear(table: *Table) callconv(.c) void {
            if (table.key_count == 0) return;
            for (0..bucketCount(table)) |i| table.metadata[i] = empty;
            table.key_count = 0;
        }

        pub fn cleanup(table: *Table) callconv(.c) void {
            if (table.buckets_mask == 0) return;
            free(table);
            init(table);
        }
    };
}

const test_hull_size = @sizeOf(c.b3HullData);

/// Fake hulls: the hash is the hull's `hash` field, identity its bytes.
fn testHull(hulls: []c.b3HullData, i: usize, hash: u64) [*c]const c.b3HullData {
    hulls[i] = std.mem.zeroes(c.b3HullData);
    hulls[i].hash = hash;
    hulls[i].byteCount = test_hull_size;
    hulls[i].version = i; // distinct bytes, so equal hashes stay distinct keys
    return &hulls[i];
}

fn expectSameTable(comptime M: type, zig_map: *const M.Table, c_map: *const M.Table) !void {
    try std.testing.expectEqual(c_map.key_count, zig_map.key_count);
    try std.testing.expectEqual(c_map.buckets_mask, zig_map.buckets_mask);
    if (c_map.buckets_mask == 0) return;
    const n = c_map.buckets_mask + 1;
    try std.testing.expectEqualSlices(u16, c_map.metadata[0 .. n + 4], zig_map.metadata[0 .. n + 4]);
    for (0..n) |i| {
        if (c_map.metadata[i] == empty) continue;
        try std.testing.expectEqual(c_map.buckets[i].key, zig_map.buckets[i].key);
        try std.testing.expectEqual(c_map.buckets[i].val, zig_map.buckets[i].val);
    }
}

test "layout matches translate-c's HEADER_MODE b3HullMap" {
    const M = Map([*c]const c.b3HullData, c_int, c.b3HashHullData, c.b3CompareHullData);
    inline for (.{ .{ M.Table, c.b3HullMap }, .{ M.Itr, c.b3HullMap_itr }, .{ M.Bucket, c.b3HullMap_bucket } }) |pair| {
        try std.testing.expectEqual(@sizeOf(pair[1]), @sizeOf(pair[0]));
        inline for (comptime std.meta.fieldNames(pair[1])) |name| {
            try std.testing.expectEqual(@offsetOf(pair[1], name), @offsetOf(pair[0], name));
            try std.testing.expectEqual(@sizeOf(@FieldType(pair[1], name)), @sizeOf(@FieldType(pair[0], name)));
        }
    }
}

/// zig/verstable_ref.c: src/verstable.h compiled as C under the name b3RefHullMap,
/// with hull.h's key and value types, so c.b3HullMap's layout.
const ref = struct {
    const T = c.b3HullMap;
    const Itr = c.b3HullMap_itr;
    const Key = [*c]const c.b3HullData;
    fn f(comptime name: []const u8, comptime F: type) *const F {
        return @extern(*const F, .{ .name = "b3RefHullMap_" ++ name });
    }
    const init = f("init", fn (*T) callconv(.c) void);
    const bucket_count = f("bucket_count", fn (*const T) callconv(.c) usize);
    const is_end = f("is_end", fn (Itr) callconv(.c) bool);
    const insert = f("insert", fn (*T, Key, c_int) callconv(.c) Itr);
    const get_or_insert = f("get_or_insert", fn (*T, Key, c_int) callconv(.c) Itr);
    const get = f("get", fn (*const T, Key) callconv(.c) Itr);
    const erase = f("erase", fn (*T, Key) callconv(.c) bool);
    const erase_itr = f("erase_itr_extern", fn (*T, Itr) callconv(.c) Itr);
    const next = f("next", fn (Itr) callconv(.c) Itr);
    const reserve = f("reserve", fn (*T, usize) callconv(.c) bool);
    const shrink = f("shrink", fn (*T) callconv(.c) bool);
    const first = f("first", fn (*const T) callconv(.c) Itr);
    const cleanup = f("cleanup", fn (*T) callconv(.c) void);
};

test "same buckets, metadata and iteration order as C verstable.h" {
    // The Zig generic over the translated types, against verstable_ref.c's C build of the same map.
    const M = MapOf(c.b3HullMap, c.b3HullMap_itr, c.b3HashHullData, c.b3CompareHullData);
    const n = 600;
    const hulls = try std.testing.allocator.alloc(c.b3HullData, n);
    defer std.testing.allocator.free(hulls);

    var zig_map: c.b3HullMap = undefined;
    var c_map: c.b3HullMap = undefined;
    M.init(&zig_map);
    ref.init(&c_map);

    for (0..n) |i| {
        // Every third key collides on the full hash with another, to grow chains.
        const hash = hashInteger(if (i % 3 == 0) i / 3 else i);
        const key = testHull(hulls, i, hash);
        const val: c_int = @intCast(i);
        if (i % 2 == 0) {
            _ = M.insert(&zig_map, key, val);
            _ = ref.insert(&c_map, key, val);
        } else {
            _ = M.getOrInsert(&zig_map, key, val);
            _ = ref.get_or_insert(&c_map, key, val);
        }
    }
    try expectSameTable(M, &zig_map, &c_map);
    try std.testing.expectEqual(ref.bucket_count(&c_map), M.bucketCount(&zig_map));

    // Replace, and keep-existing.
    _ = M.insert(&zig_map, &hulls[5], 9999);
    _ = ref.insert(&c_map, &hulls[5], 9999);
    try std.testing.expectEqual(@as(c_int, 7), M.getOrInsert(&zig_map, &hulls[7], -1).data.*.val);
    _ = ref.get_or_insert(&c_map, &hulls[7], -1);
    try expectSameTable(M, &zig_map, &c_map);

    // Erase by key, then erase while iterating (exercises all three erase cases).
    for (0..n) |i| {
        if (i % 5 == 0) try std.testing.expectEqual(ref.erase(&c_map, &hulls[i]), M.erase(&zig_map, &hulls[i]));
    }
    try expectSameTable(M, &zig_map, &c_map);

    var zi = M.first(&zig_map);
    var ci = ref.first(&c_map);
    while (!M.isEnd(zi)) {
        try std.testing.expect(!ref.is_end(ci));
        try std.testing.expectEqual(ci.data.*.key, zi.data.*.key);
        if (@mod(zi.data.*.val, 4) == 1) {
            zi = M.eraseItr(&zig_map, zi);
            ci = ref.erase_itr(&c_map, ci);
        } else {
            zi = M.next(zi);
            ci = ref.next(ci);
        }
    }
    try std.testing.expect(ref.is_end(ci));
    try expectSameTable(M, &zig_map, &c_map);

    for (0..n) |i| {
        const zg = M.get(&zig_map, &hulls[i]);
        const cg = ref.get(&c_map, &hulls[i]);
        try std.testing.expectEqual(ref.is_end(cg), M.isEnd(zg));
        if (!M.isEnd(zg)) try std.testing.expectEqual(cg.data.*.val, zg.data.*.val);
    }

    try std.testing.expectEqual(ref.shrink(&c_map), M.shrink(&zig_map));
    try expectSameTable(M, &zig_map, &c_map);
    try std.testing.expectEqual(ref.reserve(&c_map, 5000), M.reserve(&zig_map, 5000));
    try expectSameTable(M, &zig_map, &c_map);

    var clone: c.b3HullMap = undefined;
    try std.testing.expect(M.initClone(&clone, &zig_map));
    try expectSameTable(M, &clone, &c_map);
    M.clear(&clone);
    try std.testing.expectEqual(@as(usize, 0), M.size(&clone));
    try std.testing.expect(M.isEnd(M.first(&clone)));
    M.cleanup(&clone);

    M.cleanup(&zig_map);
    ref.cleanup(&c_map);
    try std.testing.expectEqual(@as(i64, 0), c.b3GetByteCount());
}

test "integer keys widen to u64 as the C" {
    const M = Map(u32, c_int, hashInteger, cmprInteger);
    var map: M.Table = undefined;
    M.init(&map);
    try std.testing.expect(M.isEnd(M.get(&map, 3)));
    for (0..100) |i| _ = M.insert(&map, @intCast(i * 7919), @intCast(i));
    try std.testing.expectEqual(@as(usize, 100), M.size(&map));
    try std.testing.expectEqual(@as(usize, 128), M.bucketCount(&map)); // 100 > 64 * 0.9
    try std.testing.expectEqual(@as(c_int, 42), M.get(&map, 42 * 7919).data.*.val);
    var count: usize = 0;
    var itr = M.first(&map);
    while (!M.isEnd(itr)) : (itr = M.next(itr)) count += 1;
    try std.testing.expectEqual(@as(usize, 100), count);
    M.cleanup(&map);
    try std.testing.expectEqual(@as(i64, 0), c.b3GetByteCount());
}

test "wyhash matches verstable.h's vt_wyhash" {
    // From the C vt_wyhash over bytes i * 37 + 11, at lengths covering each branch.
    const vectors = [_]struct { usize, u64 }{
        .{ 0, 0x93228a4de0eec5a2 },
        .{ 1, 0x568a86e1eb48f85e },
        .{ 2, 0x62c4d2cf0cabaa7a },
        .{ 3, 0x918ad54113cd1ff2 },
        .{ 4, 0xbac5b23f59b4caf8 },
        .{ 7, 0xfab2f1a798eef84a },
        .{ 8, 0x96d6d732417cc1a2 },
        .{ 15, 0x0459ae885ccf293e },
        .{ 16, 0x857e6cd92961fb56 },
        .{ 17, 0x32fac1e1afce6651 },
        .{ 24, 0x4e7603c3af1f98da },
        .{ 40, 0x9f501a5f25c94265 },
        .{ 47, 0x5e47a6d38eab463c },
        .{ 48, 0x62a44d0c6ca2649d },
        .{ 49, 0x1a9006c8dc3539ed },
        .{ 95, 0xa4e4944486363386 },
        .{ 96, 0x85642ae2fd8ae29f },
        .{ 100, 0xd31625fee79b7998 },
        .{ 152, 0x7b9196be23f52a80 },
        .{ 200, 0x405e0f6d28e91f2e },
    };
    var bytes: [200]u8 = undefined;
    for (&bytes, 0..) |*byte, i| byte.* = @truncate(i * 37 + 11);
    for (vectors) |v| try std.testing.expectEqual(v[1], wyhash(&bytes, v[0]));
}
