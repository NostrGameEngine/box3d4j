package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_MAX_TASKS;

import java.util.concurrent.Semaphore;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Allocation-free Java counterpart of upstream's world-owned fixed-slot scheduler.
 */
final class B3BuiltInTaskScheduler implements B3TaskScheduler, AutoCloseable {
    private static final int FREE = 0;
    private static final int PENDING = 1;
    private static final int CLAIMED = 2;
    private static final int COMPLETE = 3;
    private static final AtomicInteger POOL_IDS = new AtomicInteger();

    private final int workerCount;
    private final TaskSlot[] tasks = new TaskSlot[B3_MAX_TASKS];
    private final AtomicInteger nextSlot = new AtomicInteger();
    private final AtomicInteger scanCursor = new AtomicInteger();
    private final Semaphore taskSemaphore = new Semaphore(0);
    private final Thread[] threads;
    private volatile boolean shutdown;

    B3BuiltInTaskScheduler(int workerCount) {
        this.workerCount = workerCount;
        for (int i = 0; i < tasks.length; ++i) {
            tasks[i] = new TaskSlot();
        }
        int poolId = POOL_IDS.incrementAndGet();
        threads = new Thread[Math.max(0, workerCount - 1)];
        for (int i = 0; i < threads.length; ++i) {
            Thread thread = new Thread(this::workerMain,
                    String.format("box3d_worker_%02d_%02d", poolId, i + 1));
            thread.setDaemon(true);
            threads[i] = thread;
            thread.start();
        }
    }

    @Override
    public int workerCount() {
        return workerCount;
    }

    @Override
    public Object enqueue(b3TaskCallback task, Object taskContext, String taskName) {
        int index = nextSlot.getAndIncrement();
        if (index >= tasks.length) {
            nextSlot.decrementAndGet();
            throw new IllegalStateException("Box3D scheduler exceeded " + B3_MAX_TASKS + " tasks");
        }
        TaskSlot slot = tasks[index];
        slot.callback = task;
        slot.context = taskContext;
        slot.failure = null;
        slot.status.set(PENDING);
        taskSemaphore.release();
        return slot;
    }

    @Override
    public void finish(Object taskHandle) {
        if (taskHandle == null) {
            return;
        }
        TaskSlot target = (TaskSlot) taskHandle;
        while (target.status.get() != COMPLETE) {
            if (!executeOne()) {
                Thread.onSpinWait();
            }
        }
        throwTaskFailure(target.failure);
    }

    /**
     * Called at a completed world-step boundary, after every returned handle was finished.
     */
    void reset() {
        int count = nextSlot.get();
        for (int i = 0; i < count; ++i) {
            TaskSlot slot = tasks[i];
            if (slot.status.get() != COMPLETE) {
                throw new IllegalStateException("cannot reset Box3D scheduler with an active task");
            }
            slot.callback = null;
            slot.context = null;
            slot.failure = null;
            slot.status.set(FREE);
        }
        nextSlot.set(0);
        scanCursor.set(0);
        taskSemaphore.drainPermits();
    }

    private void workerMain() {
        while (true) {
            try {
                taskSemaphore.acquire();
            } catch (InterruptedException interrupted) {
                if (shutdown) {
                    return;
                }
                continue;
            }
            if (shutdown) {
                return;
            }
            while (executeOne()) {
                // Drain every task already published, matching upstream's scheduler.
            }
        }
    }

    private boolean executeOne() {
        int count = Math.min(nextSlot.get(), tasks.length);
        if (count == 0) {
            return false;
        }
        int first = Math.floorMod(scanCursor.getAndIncrement(), count);
        int index = first;
        for (int offset = 0; offset < count; ++offset) {
            TaskSlot slot = tasks[index];
            if (slot.status.compareAndSet(PENDING, CLAIMED)) {
                try {
                    slot.callback.invoke(slot.context);
                } catch (Throwable failure) {
                    slot.failure = failure;
                } finally {
                    slot.status.set(COMPLETE);
                }
                return true;
            }
            if (++index == count) {
                index = 0;
            }
        }
        return false;
    }

    private static void throwTaskFailure(Throwable failure) {
        if (failure == null) {
            return;
        }
        if (failure instanceof RuntimeException) {
            throw (RuntimeException) failure;
        }
        if (failure instanceof Error) {
            throw (Error) failure;
        }
        throw new IllegalStateException("Box3D task failed", failure);
    }

    @Override
    public void close() {
        shutdown = true;
        taskSemaphore.release(threads.length);
        for (Thread thread : threads) {
            boolean interrupted = false;
            while (thread.isAlive()) {
                try {
                    thread.join();
                } catch (InterruptedException exception) {
                    interrupted = true;
                }
            }
            if (interrupted) {
                Thread.currentThread().interrupt();
            }
        }
    }

    private static final class TaskSlot {
        final AtomicInteger status = new AtomicInteger(FREE);
        b3TaskCallback callback;
        Object context;
        volatile Throwable failure;
    }
}
