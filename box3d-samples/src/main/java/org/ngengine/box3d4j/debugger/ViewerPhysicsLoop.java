package org.ngengine.box3d4j.debugger;

import java.util.concurrent.Callable;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.TimeUnit;

/**
 * Single-owner physics lane for the graphical debugger.
 *
 * <p>The jME update thread only polls completed work. It never waits for a normal physics tick;
 * waiting is reserved for lifecycle operations such as closing the application.</p>
 */
final class ViewerPhysicsLoop implements AutoCloseable {
    private final ExecutorService executor;
    private Future<BatchResult> inFlight;
    private boolean closed;

    ViewerPhysicsLoop() {
        ThreadFactory factory = (Runnable runnable) -> {
            Thread thread = new Thread(runnable, "box3d4j_viewer_physics");
            thread.setDaemon(true);
            return thread;
        };
        executor = Executors.newSingleThreadExecutor(factory);
    }

    void submit(Callable<BatchResult> batch) {
        if (closed) {
            throw new IllegalStateException("viewer physics loop is closed");
        }
        if (inFlight != null) {
            throw new IllegalStateException("physics batch already in flight");
        }
        inFlight = executor.submit(batch);
    }

    boolean isRunning() {
        return inFlight != null;
    }

    /**
     * Returns immediately, including while the current physics batch is still running.
     */
    BatchResult poll() {
        Future<BatchResult> current = inFlight;
        if (current == null || !current.isDone()) {
            return null;
        }
        inFlight = null;
        return completed(current);
    }

    /**
     * Lifecycle-only barrier. Never called by the steady-state jME update loop.
     */
    BatchResult awaitIdle() {
        Future<BatchResult> current = inFlight;
        if (current == null) {
            return null;
        }
        inFlight = null;
        return completed(current);
    }

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        awaitIdle();
        executor.shutdown();
        try {
            if (!executor.awaitTermination(5, TimeUnit.SECONDS)) {
                executor.shutdownNow();
            }
        } catch (InterruptedException exception) {
            executor.shutdownNow();
            Thread.currentThread().interrupt();
        }
    }

    private static BatchResult completed(Future<BatchResult> future) {
        try {
            return future.get();
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            throw new IllegalStateException("interrupted while joining viewer physics", exception);
        } catch (ExecutionException exception) {
            Throwable cause = exception.getCause();
            if (cause instanceof RuntimeException) {
                throw (RuntimeException) cause;
            }
            if (cause instanceof Error) {
                throw (Error) cause;
            }
            throw new IllegalStateException("viewer physics batch failed", cause);
        }
    }

    static final class BatchResult {
        final int requestedSteps;
        final int advancedSteps;
        final boolean playback;
        final boolean atEnd;
        final boolean hadCommands;

        BatchResult(int requestedSteps, int advancedSteps, boolean playback, boolean atEnd,
                boolean hadCommands) {
            this.requestedSteps = requestedSteps;
            this.advancedSteps = advancedSteps;
            this.playback = playback;
            this.atEnd = atEnd;
            this.hadCommands = hadCommands;
        }
    }
}
