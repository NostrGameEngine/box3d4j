package org.ngengine.box3d4j;

/**
 * Waits until a previously submitted Box3D task has completed.
 */
@FunctionalInterface
public interface b3FinishTaskCallback {
    void invoke(Object userTask, Object userContext);
}
