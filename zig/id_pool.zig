//! Port of src/id_pool.c. The inline getters stay in id_pool.h.
const base = @import("base.zig");
const array = @import("array.zig");
const c = base.c;

pub export fn b3CreateIdPool() c.b3IdPool {
    var pool: c.b3IdPool = .{};
    array.reserve(&pool.freeArray, 32);
    return pool;
}

pub export fn b3DestroyIdPool(pool: *c.b3IdPool) void {
    array.destroy(&pool.freeArray);
    pool.* = .{};
}

pub export fn b3AllocId(pool: *c.b3IdPool) c_int {
    const count = pool.freeArray.count;
    if (count > 0) {
        const id = array.pop(&pool.freeArray);
        return id;
    }

    const id = pool.nextIndex;
    pool.nextIndex += 1;
    return id;
}

pub export fn b3FreeId(pool: *c.b3IdPool, id: c_int) void {
    base.assert(pool.nextIndex > 0);
    base.assert(0 <= id and id < pool.nextIndex);

    // todo does not work with assertion above
    // should probably be `id == pool->nextIndex - 1`
    if (id == pool.nextIndex) {
        pool.nextIndex -= 1;
        return;
    }

    array.push(&pool.freeArray, id);
}

pub export fn b3ValidateFreeId(pool: *const c.b3IdPool, id: c_int) void {
    if (c.B3_ENABLE_VALIDATION == 0) return;

    const freeCount: usize = @intCast(pool.freeArray.count);
    for (0..freeCount) |i| {
        if (pool.freeArray.data[i] == id) {
            return;
        }
    }

    base.assert(false);
}
