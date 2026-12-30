package org.ngengine.box3d4j;

/**
 * Staged scheduler callback receiving a task type such as {@link B3#b3_taskSolver}.
 * A scheduler without a finish callback must start every submitted task independently.
 */
@FunctionalInterface
public interface b3EnqueueTypedTaskCallback {
    Object invoke(b3TaskCallback task, Object taskContext, Object userContext, int taskType);
}
