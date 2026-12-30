package org.ngengine.box3d4j;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * One unit of a staged world step. Invoke {@code fcn.invoke(context)} exactly once.
 * A deferred task can overlap the next batch until it appears in the join list.
 */
public final class b3Task {
    public final b3TaskCallback fcn;
    public final Object context;
    public final int type;
    public final boolean deferred;

    private final AtomicBoolean started = new AtomicBoolean();
    private final CountDownLatch done = new CountDownLatch(1);
    private Throwable failure;

    b3Task(int type, b3TaskCallback callback, Object context, boolean deferred) {
        this.type = type;
        this.context = context;
        this.deferred = deferred;
        fcn = (Object argument) -> {
            if (argument != context || !started.compareAndSet(false, true)) {
                throw new IllegalStateException("Invalid or repeated Box3D task");
            }
            try {
                callback.invoke(argument);
            } catch (RuntimeException | Error cause) {
                failure = cause;
                throw cause;
            } finally {
                done.countDown();
            }
        };
    }

    boolean finished() {
        return done.getCount() == 0;
    }

    void await() {
        boolean interrupted = false;
        while (!finished()) {
            try {
                done.await();
            } catch (InterruptedException exception) {
                interrupted = true;
            }
        }
        if (interrupted) {
            Thread.currentThread().interrupt();
        }
    }

    Throwable failure() {
        return failure;
    }
}
