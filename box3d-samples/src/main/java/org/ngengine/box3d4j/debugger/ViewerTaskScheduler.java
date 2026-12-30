package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.B3_MAX_WORKERS;

import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.FutureTask;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.atomic.AtomicInteger;
import org.ngengine.box3d4j.B3TaskScheduler;
import org.ngengine.box3d4j.b3TaskCallback;

/**
 * Viewer-owned adapter for Box3D's task callbacks.
 */
final class ViewerTaskScheduler implements B3TaskScheduler, AutoCloseable {
    private static final AtomicInteger POOL_IDS = new AtomicInteger();

    private volatile int workerCount;
    private volatile ExecutorService executor;
    private boolean closed;

    ViewerTaskScheduler(int workerCount) {
        if (workerCount < 1 || workerCount > B3_MAX_WORKERS) {
            throw new IllegalArgumentException("workerCount must be in [1, " + B3_MAX_WORKERS + "]");
        }
        this.workerCount = workerCount;
        this.executor = createExecutor(workerCount);
    }

    private static ExecutorService createExecutor(int workerCount) {
        if (workerCount == 1) {
            return null;
        }
        int poolId = POOL_IDS.incrementAndGet();
        AtomicInteger workerIds = new AtomicInteger();
        ThreadFactory factory = (Runnable runnable) -> {
            Thread thread = new Thread(runnable, String.format(
                    "box3d4j_viewer_%02d_%02d", poolId, workerIds.incrementAndGet()));
            thread.setDaemon(true);
            return thread;
        };
        // Box3D enqueues worker zero as well as racing it on the stepping thread. The queued
        // worker zero exits immediately when the caller wins; keeping workerCount pool slots
        // ensures workers 1..N-1 are never starved when the queued worker zero wins instead.
        return Executors.newFixedThreadPool(workerCount, factory);
    }

    @Override
    public int workerCount() {
        return workerCount;
    }

    @Override
    public synchronized Object enqueue(b3TaskCallback task, Object taskContext, String taskName) {
        if (closed) {
            throw new IllegalStateException("viewer task scheduler is closed");
        }
        FutureTask<Void> future = new FutureTask<>(() -> {
            task.invoke(taskContext);
            return null;
        });
        ExecutorService current = executor;
        if (current != null) {
            current.execute(future);
        }
        return future;
    }

    /**
     * Resize only at a Box3D step boundary, after every submitted task has been joined.
     */
    synchronized void resize(int nextWorkerCount) {
        if (nextWorkerCount < 1 || nextWorkerCount > B3_MAX_WORKERS) {
            throw new IllegalArgumentException("workerCount must be in [1, " + B3_MAX_WORKERS + "]");
        }
        if (closed) {
            throw new IllegalStateException("viewer task scheduler is closed");
        }
        if (nextWorkerCount == workerCount) {
            return;
        }
        ExecutorService previous = executor;
        executor = createExecutor(nextWorkerCount);
        workerCount = nextWorkerCount;
        // Box3D joins every handle before returning from b3World_Step, so no submitted task
        // remains here. shutdown() is deliberately non-blocking for the jME render thread.
        if (previous != null) {
            previous.shutdown();
        }
    }

    @Override
    public void finish(Object taskHandle) {
        if (taskHandle == null) {
            return;
        }
        @SuppressWarnings("unchecked")
        FutureTask<Void> future = (FutureTask<Void>) taskHandle;
        // Match upstream: the stepping thread helps if a worker has not claimed this task.
        future.run();
        try {
            future.get();
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            throw new IllegalStateException("interrupted while waiting for viewer physics task", exception);
        } catch (ExecutionException exception) {
            Throwable cause = exception.getCause();
            if (cause instanceof RuntimeException) {
                throw (RuntimeException) cause;
            }
            if (cause instanceof Error) {
                throw (Error) cause;
            }
            throw new IllegalStateException("viewer physics task failed", cause);
        }
    }

    @Override
    public synchronized void close() {
        if (closed) {
            return;
        }
        closed = true;
        ExecutorService current = executor;
        executor = null;
        if (current != null) {
            current.shutdownNow();
        }
    }
}
