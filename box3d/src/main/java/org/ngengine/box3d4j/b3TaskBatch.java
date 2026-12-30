package org.ngengine.box3d4j;

/**
 * Tasks ready for execution and previously deferred tasks due for completion.
 * An empty batch means the step has ended.
 */
public final class b3TaskBatch {
    public final b3Task[] tasks;
    public final int count;
    public final b3Task[] joinTasks;
    public final int joinCount;

    b3TaskBatch(b3Task[] tasks, b3Task[] joinTasks) {
        this.tasks = tasks;
        this.count = tasks.length;
        this.joinTasks = joinTasks;
        this.joinCount = joinTasks.length;
    }
}
