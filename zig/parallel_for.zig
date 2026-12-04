//! Port of src/parallel_for.c: the step's task batch and the block-claiming
//! parallel-for on top of it.
const base = @import("base.zig");
const atomic = @import("scheduler.zig").atomic;
const c = base.c;

fn runStepTask(taskContext: ?*anyopaque) callconv(.c) void {
    const task: *c.b3StepTask = @ptrCast(@alignCast(taskContext.?));
    const stepContext: *c.b3StepContext = task.stepContext;

    task.fcn.?(task.context);

    const index = (@intFromPtr(task) - @intFromPtr(&stepContext.stepTasks)) / @sizeOf(c.b3StepTask);
    if (stepContext.tasks[index].deferred) {
        if (atomic.fetchAddInt(&stepContext.treePending, -1) == 1 and stepContext.signalSemaphores) {
            c.b3SignalSemaphore(stepContext.treeSemaphore);
        }
    } else {
        if (atomic.fetchAddInt(&stepContext.pendingCount, -1) == 1 and stepContext.signalSemaphores) {
            c.b3SignalSemaphore(stepContext.batchSemaphore);
        }
    }
}

pub export fn b3ResetTaskBatch(stepContext: *c.b3StepContext) void {
    stepContext.batchTaskBase = 1;
    stepContext.batchTaskCount = 0;
    stepContext.joinTree = false;
}

pub export fn b3AddTask(stepContext: *c.b3StepContext, @"type": c.b3TaskType, fcn: ?*const c.b3TaskCallback, context: ?*anyopaque) void {
    const index = stepContext.batchTaskBase + stepContext.batchTaskCount;
    base.assert(1 <= index and index < c.B3_STEP_TASK_CAPACITY);

    const stepTask = &stepContext.stepTasks[@intCast(index)];
    stepTask.fcn = fcn;
    stepTask.context = context;
    stepTask.stepContext = stepContext;

    stepContext.tasks[@intCast(index)] = .{
        .fcn = runStepTask,
        .context = stepTask,
        .type = @"type",
        .deferred = false,
    };

    stepContext.batchTaskCount += 1;
    stepContext.taskCount += 1;
}

pub export fn b3StageDeferredTask(stepContext: *c.b3StepContext, @"type": c.b3TaskType, fcn: ?*const c.b3TaskCallback, context: ?*anyopaque) void {
    base.assert(stepContext.treeStaged == false);

    const stepTask = &stepContext.stepTasks[0];
    stepTask.fcn = fcn;
    stepTask.context = context;
    stepTask.stepContext = stepContext;

    stepContext.tasks[0] = .{
        .fcn = runStepTask,
        .context = stepTask,
        .type = @"type",
        .deferred = true,
    };

    stepContext.treeStaged = true;
    stepContext.taskCount += 1;
    atomic.storeInt(&stepContext.treePending, 1);
}

fn parallelForTrampoline(taskContext: ?*anyopaque) callconv(.c) void {
    const task: *c.b3ParallelForTask = @ptrCast(@alignCast(taskContext.?));
    const shared: *c.b3ParallelForShared = task.shared;
    const workerIndex = task.workerIndex;
    const context = shared.context;
    const callback = shared.callback.?;

    const blockCount = shared.blockCount;
    const blockSize = shared.blockSize;
    const itemCount = shared.itemCount;

    while (true) {
        const blockIndex = atomic.fetchAddInt(&shared.nextBlock, 1);
        if (blockIndex >= blockCount) {
            break;
        }

        const start = blockIndex * blockSize;
        var end = start + blockSize;
        if (end > itemCount) {
            end = itemCount;
        }

        callback(start, end, workerIndex, context);
    }
}

pub export fn b3StageParallelFor(world: *c.b3World, @"type": c.b3TaskType, callback: ?*const c.b3ParallelForCallback, itemCount: c_int, minRange: c_int, context: ?*anyopaque) void {
    if (itemCount <= 0) {
        return;
    }

    base.assert(minRange > 0);

    const workerCount = world.workerCount;
    base.assert(0 < workerCount and workerCount <= c.B3_MAX_WORKERS);

    // Target multiple blocks per worker to reduce thread stalls.
    // block size grows once items exceed maxBlockCount * minRange
    // so the block count stays bounded and per-block sync overhead stays low.
    // Benchmarking shows 32 is optimal for the convex pile benchmark and others.
    const blocksPerWorker = 32;
    const maxBlockCount = blocksPerWorker * workerCount;

    var blockSize: c_int = undefined;
    var blockCount: c_int = undefined;
    if (itemCount <= minRange * maxBlockCount) {
        blockSize = minRange;
        blockCount = @divTrunc(itemCount + blockSize - 1, blockSize);
    } else {
        blockSize = @divTrunc(itemCount + maxBlockCount - 1, maxBlockCount);
        blockCount = @divTrunc(itemCount + blockSize - 1, blockSize);
    }
    base.assert(blockCount >= 1);
    base.assert(blockSize * blockCount >= itemCount);

    // No point enqueueing more tasks than blocks.
    const taskCount = if (workerCount < blockCount) workerCount else blockCount;

    const stepContext: *c.b3StepContext = world.stepContext;
    const shared = &stepContext.parallelFor;
    shared.blockCount = blockCount;
    shared.blockSize = blockSize;
    shared.itemCount = itemCount;
    shared.callback = callback;
    shared.context = context;
    atomic.storeInt(&shared.nextBlock, 0);

    for (0..@intCast(taskCount)) |i| {
        const task = &stepContext.parallelForTasks[i];
        task.shared = shared;
        task.workerIndex = @intCast(i);
        c.b3AddTask(stepContext, @"type", parallelForTrampoline, task);
    }
}
