//! Port of src/timer.c: timers, mutex, semaphore and threads per platform,
//! the same four branches as the C (_WIN32, __linux__ || __EMSCRIPTEN__,
//! __APPLE__, else). b3Mutex, b3Semaphore and b3Thread are opaque in core.h,
//! defined per platform here as in the C. Threads come from the OS
//! (CreateThread / pthread_create), never std.Thread.spawn: std's fails on
//! Windows under an activation context (see C:\_git\CLAUDE.md).
const std = @import("std");
const builtin = @import("builtin");
const base = @import("base.zig");
const c = base.c;

const name_length = 16; // NAME_LENGTH

const os = builtin.os.tag;
const platform = if (os == .windows)
    Windows
else if (os == .linux or os == .emscripten)
    Posix
else if (os.isDarwin())
    Apple
else
    Unknown;

/// snprintf( dst, sizeof( dst ), "%s", name ): truncate to NAME_LENGTH - 1 and terminate.
fn copyName(dst: *[name_length]u8, name: [*:0]const u8) void {
    const n = @min(std.mem.len(name), name_length - 1);
    @memcpy(dst[0..n], name[0..n]);
    dst[n] = 0;
}

fn create(comptime T: type) *T {
    return @ptrCast(@alignCast(c.b3Alloc(@sizeOf(T)).?));
}

/// *x = (T){ 0 }; b3Free( x, sizeof( T ) );
fn destroy(comptime T: type, x: *T) void {
    x.* = std.mem.zeroes(T);
    c.b3Free(x, @sizeOf(T));
}

/// The opaque core.h structs, one layout per platform as the C defines them.
const B3Thread = platform.Thread;
const B3Mutex = platform.Mutex;
const B3Semaphore = platform.Semaphore;

const Windows = struct {
    const win = std.os.windows;
    const HANDLE = win.HANDLE;
    const DWORD = win.DWORD;
    const BOOL = c_int;
    const FALSE: BOOL = 0;
    const HRESULT = c_long;
    const LARGE_INTEGER = i64;

    const INFINITE: DWORD = 0xFFFFFFFF;
    const SEMAPHORE_ALL_ACCESS: DWORD = 0x1F0003;
    const CP_UTF8: c_uint = 65001;

    extern "kernel32" fn QueryPerformanceCounter(counter: *LARGE_INTEGER) callconv(.winapi) BOOL;
    extern "kernel32" fn QueryPerformanceFrequency(frequency: *LARGE_INTEGER) callconv(.winapi) BOOL;
    extern "kernel32" fn SwitchToThread() callconv(.winapi) BOOL;
    extern "kernel32" fn Sleep(milliseconds: DWORD) callconv(.winapi) void;
    extern "kernel32" fn InitializeCriticalSection(cs: *win.CRITICAL_SECTION) callconv(.winapi) void;
    extern "kernel32" fn DeleteCriticalSection(cs: *win.CRITICAL_SECTION) callconv(.winapi) void;
    extern "kernel32" fn EnterCriticalSection(cs: *win.CRITICAL_SECTION) callconv(.winapi) void;
    extern "kernel32" fn LeaveCriticalSection(cs: *win.CRITICAL_SECTION) callconv(.winapi) void;
    extern "kernel32" fn CreateSemaphoreExW(attributes: ?*anyopaque, initialCount: c_long, maximumCount: c_long, name: ?[*:0]const u16, flags: DWORD, desiredAccess: DWORD) callconv(.winapi) ?HANDLE;
    extern "kernel32" fn ReleaseSemaphore(semaphore: HANDLE, releaseCount: c_long, previousCount: ?*c_long) callconv(.winapi) BOOL;
    extern "kernel32" fn WaitForSingleObject(handle: HANDLE, milliseconds: DWORD) callconv(.winapi) DWORD;
    extern "kernel32" fn WaitForSingleObjectEx(handle: HANDLE, milliseconds: DWORD, alertable: BOOL) callconv(.winapi) DWORD;
    extern "kernel32" fn CloseHandle(handle: HANDLE) callconv(.winapi) BOOL;
    extern "kernel32" fn GetModuleHandleW(moduleName: ?[*:0]const u16) callconv(.winapi) ?win.HMODULE;
    extern "kernel32" fn GetProcAddress(module: win.HMODULE, procName: [*:0]const u8) callconv(.winapi) ?*const anyopaque;
    extern "kernel32" fn GetCurrentThread() callconv(.winapi) HANDLE;
    extern "kernel32" fn MultiByteToWideChar(codePage: c_uint, flags: DWORD, multiByte: [*]const u8, multiByteCount: c_int, wide: ?[*]u16, wideCount: c_int) callconv(.winapi) c_int;
    extern "kernel32" fn CreateThread(attributes: ?*anyopaque, stackSize: usize, start: *const fn (?*anyopaque) callconv(.winapi) DWORD, parameter: ?*anyopaque, creationFlags: DWORD, threadId: ?*DWORD) callconv(.winapi) ?HANDLE;

    var s_invFrequency: f64 = 0.0;

    fn getTicks() u64 {
        var counter: LARGE_INTEGER = undefined;
        _ = QueryPerformanceCounter(&counter);
        return @bitCast(counter);
    }

    fn invFrequency() f64 {
        if (s_invFrequency == 0.0) {
            var frequency: LARGE_INTEGER = undefined;
            _ = QueryPerformanceFrequency(&frequency);

            s_invFrequency = @floatFromInt(frequency);
            if (s_invFrequency > 0.0) {
                s_invFrequency = 1000.0 / s_invFrequency;
            }
        }
        return s_invFrequency;
    }

    fn milliseconds(ticks: u64, ticksNow: u64) f32 {
        return @floatCast(invFrequency() * @as(f64, @floatFromInt(ticksNow -% ticks)));
    }

    fn yield() void {
        _ = SwitchToThread();
    }

    fn sleep(ms: c_int) void {
        Sleep(@bitCast(ms));
    }

    const Mutex = extern struct { cs: win.CRITICAL_SECTION };

    fn mutexInit(m: *Mutex) void {
        InitializeCriticalSection(&m.cs);
    }
    fn mutexDeinit(m: *Mutex) void {
        DeleteCriticalSection(&m.cs);
    }
    fn mutexLock(m: *Mutex) void {
        EnterCriticalSection(&m.cs);
    }
    fn mutexUnlock(m: *Mutex) void {
        LeaveCriticalSection(&m.cs);
    }

    const Semaphore = extern struct { semaphore: ?HANDLE };

    fn semaphoreInit(s: *Semaphore, initCount: c_int) void {
        s.semaphore = CreateSemaphoreExW(null, initCount, std.math.maxInt(c_int), null, 0, SEMAPHORE_ALL_ACCESS);
    }
    fn semaphoreDeinit(s: *Semaphore) void {
        _ = CloseHandle(s.semaphore.?);
    }
    fn semaphoreWait(s: *Semaphore) void {
        _ = WaitForSingleObjectEx(s.semaphore.?, INFINITE, FALSE);
    }
    fn semaphoreSignal(s: *Semaphore) void {
        _ = ReleaseSemaphore(s.semaphore.?, 1, null);
    }

    const Thread = extern struct {
        thread: ?HANDLE,
        function: ?*const c.b3ThreadFunction,
        context: ?*anyopaque,
        name: [name_length]u8,
    };

    const SetThreadDescriptionFn = *const fn (HANDLE, [*:0]const u16) callconv(.winapi) HRESULT;

    // SetThreadDescription exists on Windows 10 1607+. Resolve it dynamically so
    // older Windows versions still link. Resolved once, cached for subsequent calls.
    var pfn: ?SetThreadDescriptionFn = null;
    var resolved: c_int = 0;

    fn setCurrentThreadName(name: [*:0]const u8) void {
        if (name[0] == 0) {
            return;
        }

        if (resolved == 0) {
            if (GetModuleHandleW(std.unicode.utf8ToUtf16LeStringLiteral("kernel32.dll"))) |kernel| {
                pfn = @ptrCast(GetProcAddress(kernel, "SetThreadDescription"));
            }
            resolved = 1;
        }

        const setThreadDescription = pfn orelse return;

        var wide: [name_length]u16 = undefined;
        const n = MultiByteToWideChar(CP_UTF8, 0, name, -1, &wide, wide.len);
        if (n > 0) {
            _ = setThreadDescription(GetCurrentThread(), @ptrCast(&wide));
        }
    }

    fn threadStart(param: ?*anyopaque) callconv(.winapi) DWORD {
        const t: *Thread = @ptrCast(@alignCast(param.?));
        setCurrentThreadName(@ptrCast(&t.name));
        t.function.?(t.context);
        return 0;
    }

    fn threadStartOs(t: *Thread) void {
        t.thread = CreateThread(null, 0, threadStart, t, 0, null);
    }

    fn threadJoin(t: *Thread) void {
        _ = WaitForSingleObject(t.thread.?, INFINITE);
        _ = CloseHandle(t.thread.?);
    }
};

/// __linux__ || __EMSCRIPTEN__
const Posix = struct {
    const pthread_mutex_t = std.c.pthread_mutex_t;
    const pthread_t = std.c.pthread_t;

    extern "c" fn clock_gettime(clk_id: std.c.clockid_t, tp: *std.c.timespec) c_int;
    extern "c" fn nanosleep(rqtp: *const std.c.timespec, rmtp: ?*std.c.timespec) c_int;
    extern "c" fn sched_yield() c_int;
    extern "c" fn pthread_mutex_init(mutex: *pthread_mutex_t, attr: ?*const anyopaque) c_int;
    extern "c" fn pthread_setname_np(thread: pthread_t, name: [*:0]const u8) c_int;
    extern "c" fn emscripten_get_now() f64;

    fn getTicks() u64 {
        if (os == .emscripten) {
            // clock_gettime doesn't work well in emscripten (issue 165).
            return @intFromFloat(emscripten_get_now() * 1000000.0);
        }
        var ts: std.c.timespec = undefined;
        _ = clock_gettime(.MONOTONIC, &ts);
        return @bitCast(@as(i64, ts.sec) * 1000000000 + ts.nsec);
    }

    fn milliseconds(ticks: u64, ticksNow: u64) f32 {
        return @floatCast(@as(f64, @floatFromInt(ticksNow -% ticks)) / 1000000.0);
    }

    fn yield() void {
        _ = sched_yield();
    }

    fn sleep(ms: c_int) void {
        sleepTimespec(ms, nanosleep);
    }

    const Mutex = extern struct { mtx: pthread_mutex_t };

    fn mutexInit(m: *Mutex) void {
        _ = pthread_mutex_init(&m.mtx, null);
    }
    fn mutexDeinit(m: *Mutex) void {
        _ = std.c.pthread_mutex_destroy(&m.mtx);
    }
    fn mutexLock(m: *Mutex) void {
        _ = std.c.pthread_mutex_lock(&m.mtx);
    }
    fn mutexUnlock(m: *Mutex) void {
        _ = std.c.pthread_mutex_unlock(&m.mtx);
    }

    const Semaphore = extern struct { semaphore: std.c.sem_t };

    fn semaphoreInit(s: *Semaphore, initCount: c_int) void {
        _ = std.c.sem_init(&s.semaphore, 0, @bitCast(initCount));
    }
    fn semaphoreDeinit(s: *Semaphore) void {
        _ = std.c.sem_destroy(&s.semaphore);
    }
    fn semaphoreWait(s: *Semaphore) void {
        _ = std.c.sem_wait(&s.semaphore);
    }
    fn semaphoreSignal(s: *Semaphore) void {
        _ = std.c.sem_post(&s.semaphore);
    }

    const Thread = PthreadThread;

    fn setCurrentThreadName(name: [*:0]const u8) void {
        if (name[0] == 0) {
            return;
        }

        if (os == .linux) {
            // Linux caps thread names at 15 chars + null terminator.
            var truncated: [name_length]u8 = undefined;
            copyName(&truncated, name);
            _ = pthread_setname_np(std.c.pthread_self(), @ptrCast(&truncated));
        }
    }

    fn threadStartOs(t: *Thread) void {
        pthreadStart(t, @This());
    }
    fn threadJoin(t: *Thread) void {
        _ = std.c.pthread_join(t.thread, null);
    }
};

const Apple = struct {
    const pthread_mutex_t = std.c.pthread_mutex_t;

    extern "c" fn nanosleep(rqtp: *const std.c.timespec, rmtp: ?*std.c.timespec) c_int;
    extern "c" fn sched_yield() c_int;
    extern "c" fn pthread_mutex_init(mutex: *pthread_mutex_t, attr: ?*const anyopaque) c_int;
    extern "c" fn pthread_setname_np(name: [*:0]const u8) c_int;
    extern "c" fn dispatch_semaphore_create(value: c_long) ?*anyopaque;
    extern "c" fn dispatch_semaphore_signal(dsema: ?*anyopaque) c_long;
    extern "c" fn dispatch_semaphore_wait(dsema: ?*anyopaque, timeout: u64) c_long;
    extern "c" fn dispatch_release(object: ?*anyopaque) void;
    const DISPATCH_TIME_FOREVER: u64 = ~@as(u64, 0);

    var s_invFrequency: f64 = 0.0;

    fn getTicks() u64 {
        return std.c.mach_absolute_time();
    }

    fn invFrequency() f64 {
        if (s_invFrequency == 0) {
            var timebase: std.c.mach_timebase_info_data = undefined;
            _ = std.c.mach_timebase_info(&timebase);

            // convert to ns then to ms
            s_invFrequency = 1e-6 * @as(f64, @floatFromInt(timebase.numer)) / @as(f64, @floatFromInt(timebase.denom));
        }
        return s_invFrequency;
    }

    fn milliseconds(ticks: u64, ticksNow: u64) f32 {
        return @floatCast(invFrequency() * @as(f64, @floatFromInt(ticksNow -% ticks)));
    }

    fn yield() void {
        _ = sched_yield();
    }

    fn sleep(ms: c_int) void {
        sleepTimespec(ms, nanosleep);
    }

    const Mutex = extern struct { mtx: pthread_mutex_t };

    fn mutexInit(m: *Mutex) void {
        _ = pthread_mutex_init(&m.mtx, null);
    }
    fn mutexDeinit(m: *Mutex) void {
        _ = std.c.pthread_mutex_destroy(&m.mtx);
    }
    fn mutexLock(m: *Mutex) void {
        _ = std.c.pthread_mutex_lock(&m.mtx);
    }
    fn mutexUnlock(m: *Mutex) void {
        _ = std.c.pthread_mutex_unlock(&m.mtx);
    }

    const Semaphore = extern struct { semaphore: ?*anyopaque, initialCount: c_int };

    fn semaphoreInit(s: *Semaphore, initCount: c_int) void {
        s.semaphore = dispatch_semaphore_create(initCount);
        s.initialCount = initCount;
    }
    fn semaphoreDeinit(s: *Semaphore) void {
        // libdispatch aborts if the current count is less than the initial count at release time.
        // Pad with signals so the invariant always holds; no one is waiting at this point.
        var i: c_int = 0;
        while (i < s.initialCount) : (i += 1) {
            _ = dispatch_semaphore_signal(s.semaphore);
        }
        dispatch_release(s.semaphore);
    }
    fn semaphoreWait(s: *Semaphore) void {
        _ = dispatch_semaphore_wait(s.semaphore, DISPATCH_TIME_FOREVER);
    }
    fn semaphoreSignal(s: *Semaphore) void {
        _ = dispatch_semaphore_signal(s.semaphore);
    }

    const Thread = PthreadThread;

    // macOS pthread_setname_np takes only the name, it always names the calling thread.
    fn setCurrentThreadName(name: [*:0]const u8) void {
        if (name[0] == 0) {
            return;
        }
        _ = pthread_setname_np(name);
    }

    fn threadStartOs(t: *Thread) void {
        pthreadStart(t, @This());
    }
    fn threadJoin(t: *Thread) void {
        _ = std.c.pthread_join(t.thread, null);
    }
};

/// Neither Windows, Linux, Emscripten nor Apple: no clock, no locks, and a
/// "thread" runs its function at creation.
const Unknown = struct {
    fn getTicks() u64 {
        return 0;
    }
    fn milliseconds(_: u64, _: u64) f32 {
        return 0.0;
    }
    fn yield() void {}
    fn sleep(_: c_int) void {}

    const Mutex = extern struct { dummy: c_int };
    fn mutexInit(m: *Mutex) void {
        m.dummy = 42;
    }
    fn mutexDeinit(_: *Mutex) void {}
    fn mutexLock(_: *Mutex) void {}
    fn mutexUnlock(_: *Mutex) void {}

    const Semaphore = extern struct { dummy: c_int };
    fn semaphoreInit(s: *Semaphore, _: c_int) void {
        s.dummy = 42;
    }
    fn semaphoreDeinit(_: *Semaphore) void {}
    fn semaphoreWait(_: *Semaphore) void {}
    fn semaphoreSignal(_: *Semaphore) void {}

    const Thread = extern struct { dummy: c_int };
};

/// The pthread b3Thread of the Linux and Apple branches.
const PthreadThread = extern struct {
    thread: std.c.pthread_t,
    function: ?*const c.b3ThreadFunction,
    context: ?*anyopaque,
    name: [name_length]u8,
};

fn pthreadStart(t: *PthreadThread, comptime P: type) void {
    const start = struct {
        fn start(param: ?*anyopaque) callconv(.c) ?*anyopaque {
            const thread: *PthreadThread = @ptrCast(@alignCast(param.?));
            P.setCurrentThreadName(@ptrCast(&thread.name));
            thread.function.?(thread.context);
            return null;
        }
    }.start;
    _ = std.c.pthread_create(&t.thread, null, start, t);
}

fn sleepTimespec(milliseconds: c_int, nanosleep: anytype) void {
    var ts: std.c.timespec = undefined;
    ts.sec = @divTrunc(milliseconds, 1000);
    ts.nsec = @as(c_long, @rem(milliseconds, 1000)) * 1000000;
    _ = nanosleep(&ts, null);
}

pub export fn b3GetTicks() u64 {
    return platform.getTicks();
}

pub export fn b3GetMilliseconds(ticks: u64) f32 {
    const ticksNow = b3GetTicks();
    return platform.milliseconds(ticks, ticksNow);
}

pub export fn b3GetMillisecondsAndReset(ticks: *u64) f32 {
    const ticksNow = b3GetTicks();
    const ms = platform.milliseconds(ticks.*, ticksNow);
    ticks.* = ticksNow;
    return ms;
}

pub export fn b3Yield() void {
    platform.yield();
}

pub export fn b3Sleep(milliseconds: c_int) void {
    platform.sleep(milliseconds);
}

pub export fn b3CreateMutex() *B3Mutex {
    const m = create(B3Mutex);
    platform.mutexInit(m);
    return m;
}

pub export fn b3DestroyMutex(m: *B3Mutex) void {
    platform.mutexDeinit(m);
    destroy(B3Mutex, m);
}

pub export fn b3LockMutex(m: *B3Mutex) void {
    platform.mutexLock(m);
}

pub export fn b3UnlockMutex(m: *B3Mutex) void {
    platform.mutexUnlock(m);
}

pub export fn b3CreateSemaphore(initCount: c_int) *B3Semaphore {
    const s = create(B3Semaphore);
    platform.semaphoreInit(s, initCount);
    return s;
}

pub export fn b3DestroySemaphore(s: *B3Semaphore) void {
    platform.semaphoreDeinit(s);
    destroy(B3Semaphore, s);
}

pub export fn b3WaitSemaphore(s: *B3Semaphore) void {
    platform.semaphoreWait(s);
}

pub export fn b3SignalSemaphore(s: *B3Semaphore) void {
    platform.semaphoreSignal(s);
}

/// Name may be NULL, otherwise it is copied.
pub export fn b3CreateThread(function: ?*const c.b3ThreadFunction, context: ?*anyopaque, name: ?[*:0]const u8) *B3Thread {
    if (platform == Unknown) {
        function.?(context);
        const t = create(B3Thread);
        t.dummy = 42;
        return t;
    } else {
        const t = create(B3Thread);
        t.function = function;
        t.context = context;
        if (name) |n| {
            copyName(&t.name, n);
        } else {
            t.name[0] = 0;
        }
        platform.threadStartOs(t);
        return t;
    }
}

pub export fn b3JoinThread(t: *B3Thread) void {
    if (platform != Unknown) platform.threadJoin(t);
    destroy(B3Thread, t);
}

/// djb2 hash, folded 8 bytes per iteration to shorten the dependency chain.
/// Read little-endian so the hash value is identical across endianness
/// (preserving cross-platform determinism). Equivalent to byte-wise djb2 only
/// in spirit; values differ from the original recurrence.
pub export fn b3Hash(hash: u32, data: [*c]const u8, count: c_int) u32 {
    var result = hash;
    var i: c_int = 0;

    while (i + 8 <= count) {
        const at: usize = @intCast(i);
        const word = std.mem.readInt(u64, data[at..][0..8], .little);
        result = (result << 5) +% result +% @as(u32, @truncate(word));
        result = (result << 5) +% result +% @as(u32, @truncate(word >> 32));
        i += 8;
    }

    while (i < count) {
        result = (result << 5) +% result +% data[@intCast(i)];
        i += 1;
    }

    return result;
}

test "threads, mutex and semaphore through the platform branch" {
    const Shared = struct {
        mutex: *B3Mutex,
        done: *B3Semaphore,
        count: c_int = 0,

        fn run(context: ?*anyopaque) callconv(.c) void {
            const self: *@This() = @ptrCast(@alignCast(context.?));
            for (0..1000) |_| {
                b3LockMutex(self.mutex);
                self.count += 1;
                b3UnlockMutex(self.mutex);
            }
            b3SignalSemaphore(self.done);
        }
    };
    var shared: Shared = .{ .mutex = b3CreateMutex(), .done = b3CreateSemaphore(0) };
    var threads: [4]*B3Thread = undefined;
    for (&threads) |*t| t.* = b3CreateThread(Shared.run, &shared, "box3d worker name too long");
    for (threads) |_| b3WaitSemaphore(shared.done);
    for (threads) |t| b3JoinThread(t);
    try std.testing.expectEqual(@as(c_int, 4000), shared.count);
    b3DestroySemaphore(shared.done);
    b3DestroyMutex(shared.mutex);

    var ticks = b3GetTicks();
    b3Sleep(1);
    try std.testing.expect(b3GetMillisecondsAndReset(&ticks) > 0.0);
    try std.testing.expectEqual(@as(i64, 0), c.b3GetByteCount());
}
