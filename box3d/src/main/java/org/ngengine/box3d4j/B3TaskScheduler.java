package org.ngengine.box3d4j;

/**
 * Java-friendly adapter for Box3D's task callbacks.
 * Implementations must execute each submitted task exactly once before {@link #finish(Object)} returns.
 */
public interface B3TaskScheduler {
    int workerCount();

    Object enqueue(b3TaskCallback task, Object taskContext, String taskName);

    void finish(Object taskHandle);
}
