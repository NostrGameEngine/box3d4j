package org.ngengine.box3d4j;

/**
 * Submits one Box3D task and returns an optional task handle.
 */
@FunctionalInterface
public interface b3EnqueueTaskCallback {
    Object invoke(b3TaskCallback task, Object taskContext, Object userContext, String taskName);
}
