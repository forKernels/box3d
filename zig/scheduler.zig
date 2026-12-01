//! Port of src/scheduler.c: the built-in task scheduler used when the world
//! has no user task callbacks. b3Scheduler is opaque in scheduler.h, laid out
//! here as the C does. Worker threads come from b3CreateThread (timer.c).
const std = @import("std");
const base = @import("base.zig");
const c = base.c;

/// platform.h's static inline atomics; translate-c leaves them as externs no
/// object defines. Shared by this package's ports (parallel_for, solver).
pub const atomic = struct {
    pub fn storeInt(a: *c.b3AtomicInt, value: c_int) void {
        @atomicStore(c_int, &a.value, value, .seq_cst);
    }
    pub fn loadInt(a: *c.b3AtomicInt) c_int {
        return @atomicLoad(c_int, &a.value, .seq_cst);
    }
    pub fn fetchAddInt(a: *c.b3AtomicInt, increment: c_int) c_int {
        return @atomicRmw(c_int, &a.value, .Add, increment, .seq_cst);
    }
    /// The value written to expected is ignored, as in the C.
    pub fn compareExchangeInt(a: *c.b3AtomicInt, expected: c_int, desired: c_int) bool {
        return @cmpxchgStrong(c_int, &a.value, expected, desired, .seq_cst, .seq_cst) == null;
    }
    pub fn storeU32(a: *c.b3AtomicU32, value: u32) void {
        @atomicStore(u32, &a.value, value, .seq_cst);
    }
    pub fn loadU32(a: *c.b3AtomicU32) u32 {
        return @atomicLoad(u32, &a.value, .seq_cst);
    }
};

const max_workers = c.B3_MAX_WORKERS;
const max_tasks = c.B3_MAX_TASKS;

// enum b3SchedulerTaskStatus
const scheduler_free = 0;
const scheduler_pending = 1;
const scheduler_claimed = 2;
const scheduler_complete = 3;

const SchedulerTask = extern struct {
    callback: ?*const c.b3TaskCallback,
    taskContext: ?*anyopaque,
    status: c.b3AtomicInt,
};

const SchedulerWorkerContext = extern struct {
    scheduler: *Scheduler,
    threadIndex: c_int,
};

const Scheduler = extern struct {
    threads: [max_workers]?*c.b3Thread,
    workerContexts: [max_workers]SchedulerWorkerContext,

    // total workers including main thread
    workerCount: c_int,

    // threads created = workerCount - 1
    threadCount: c_int,

    tasks: [max_tasks]SchedulerTask,
    nextSlot: c.b3AtomicInt,

    taskSemaphore: ?*c.b3Semaphore,
    shutdown: c.b3AtomicInt,
};

// Try to claim and execute one pending task.
// Returns true if work was performed, false otherwise.
fn executeOne(scheduler: *Scheduler) bool {
    const taskCount: usize = @intCast(atomic.loadInt(&scheduler.nextSlot));
    for (scheduler.tasks[0..taskCount]) |*task| {
        if (atomic.loadInt(&task.status) != scheduler_pending) {
            continue;
        }

        if (atomic.compareExchangeInt(&task.status, scheduler_pending, scheduler_claimed) == false) {
            continue;
        }

        task.callback.?(task.taskContext);

        atomic.storeInt(&task.status, scheduler_complete);
        return true;
    }

    return false;
}

// Background worker thread entry point.
fn workerMain(context: ?*anyopaque) callconv(.c) void {
    const workerContext: *SchedulerWorkerContext = @ptrCast(@alignCast(context.?));
    const scheduler = workerContext.scheduler;

    while (true) {
        c.b3WaitSemaphore(scheduler.taskSemaphore);

        if (atomic.loadInt(&scheduler.shutdown) != 0) {
            break;
        }

        // Claim and execute all available work
        while (executeOne(scheduler)) {}
    }
}

pub export fn b3CreateScheduler(workerCount: c_int) *Scheduler {
    base.assert(0 < workerCount and workerCount <= max_workers);

    const scheduler: *Scheduler = @ptrCast(@alignCast(c.b3Alloc(@sizeOf(Scheduler)).?));
    scheduler.* = std.mem.zeroes(Scheduler);

    scheduler.workerCount = workerCount;
    const threadCount = workerCount - 1;
    scheduler.threadCount = threadCount;
    scheduler.taskSemaphore = c.b3CreateSemaphore(0);
    atomic.storeInt(&scheduler.shutdown, 0);
    atomic.storeInt(&scheduler.nextSlot, 0);

    // Background threads use indices 1..workerCount-1.
    // Main thread uses index 0.
    for (0..@intCast(threadCount)) |i| {
        scheduler.workerContexts[i].scheduler = scheduler;
        scheduler.workerContexts[i].threadIndex = @intCast(i + 1);

        var name: [32]u8 = undefined;
        const n = std.mem.printSentinel(&name, "box3d_worker_{d:0>2}", .{i + 1}, 0) catch unreachable;
        scheduler.threads[i] = c.b3CreateThread(workerMain, &scheduler.workerContexts[i], n.ptr);
    }

    return scheduler;
}

pub export fn b3DestroyScheduler(scheduler: *Scheduler) void {
    atomic.storeInt(&scheduler.shutdown, 1);

    const threadCount: usize = @intCast(scheduler.threadCount);

    // Wake all background threads so they see the shutdown flag
    for (0..threadCount) |_| {
        c.b3SignalSemaphore(scheduler.taskSemaphore);
    }

    for (0..threadCount) |i| {
        c.b3JoinThread(scheduler.threads[i]);
        scheduler.threads[i] = null;
    }

    c.b3DestroySemaphore(scheduler.taskSemaphore);
    c.b3Free(scheduler, @sizeOf(Scheduler));
}

pub export fn b3ResetScheduler(scheduler: *Scheduler) void {
    atomic.storeInt(&scheduler.nextSlot, 0);
}

pub export fn b3SchedulerEnqueueTask(task: ?*const c.b3TaskCallback, taskContext: ?*anyopaque, userContext: ?*anyopaque, taskType: c.b3TaskType) ?*anyopaque {
    _ = taskType;
    const scheduler: *Scheduler = @ptrCast(@alignCast(userContext.?));

    const slot = atomic.fetchAddInt(&scheduler.nextSlot, 1);
    base.assert(slot < max_tasks);

    const schedulerTask = &scheduler.tasks[@intCast(slot)];
    schedulerTask.callback = task;
    schedulerTask.taskContext = taskContext;

    // Memory fence: status must be published after callback and context are written
    atomic.storeInt(&schedulerTask.status, scheduler_pending);

    // One wake per enqueue is enough: at most one worker picks up each task.
    c.b3SignalSemaphore(scheduler.taskSemaphore);

    return schedulerTask;
}

pub export fn b3SchedulerFinishTask(userTask: ?*anyopaque, userContext: ?*anyopaque) void {
    const waitTask: *SchedulerTask = @ptrCast(@alignCast(userTask orelse return));
    const scheduler: *Scheduler = @ptrCast(@alignCast(userContext.?));

    // Main thread helps execute any available work while waiting for the
    // target task to complete. This keeps the main thread from idling when
    // background threads are busy on other tasks from the same phase.
    while (atomic.loadInt(&waitTask.status) != scheduler_complete) {
        if (executeOne(scheduler) == false) {
            c.b3Yield();
        }
    }
}

test "scheduler runs every task with background workers" {
    const Counter = struct {
        fn run(context: ?*anyopaque) callconv(.c) void {
            _ = @atomicRmw(c_int, @as(*c_int, @ptrCast(@alignCast(context.?))), .Add, 1, .seq_cst);
        }
    };
    const scheduler = b3CreateScheduler(4);
    var counts: [64]c_int = @splat(0);
    var tasks: [64]?*anyopaque = undefined;
    for (&tasks, &counts) |*t, *n| t.* = b3SchedulerEnqueueTask(Counter.run, n, scheduler, c.b3_taskSolver);
    for (tasks) |t| b3SchedulerFinishTask(t, scheduler);
    for (counts) |n| try std.testing.expectEqual(@as(c_int, 1), n);
    b3ResetScheduler(scheduler);
    b3DestroyScheduler(scheduler);
    try std.testing.expectEqual(@as(i64, 0), c.b3GetByteCount());
}
