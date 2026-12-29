package org.box3d4j;

/**
 * World creation parameters. Initialize with {@link B3#b3DefaultWorldDef()}.
 */
public class b3WorldDef {
    public b3Vec3 gravity = new b3Vec3();
    public float restitutionThreshold;
    /**
     * Restitution passes per world step, clamped to [0, 63].
     */
    public int restitutionIterations;
    /**
     * Allows restitution impulses to propagate through touching contacts.
     */
    public boolean enableRestitutionPropagation;
    public float hitEventThreshold;
    public float contactHertz;
    public float contactDampingRatio;
    public float contactSpeed;
    public float maximumLinearSpeed;
    /**
     * Principal inertia deviation below which gyroscopic torque is skipped, clamped to [0, 1].
     * A changed tolerance takes effect when body mass data is next computed.
     */
    public float isotropicInertiaTolerance;
    public b3FrictionCallback frictionCallback;
    public b3RestitutionCallback restitutionCallback;
    public boolean enableSleep;
    public boolean enableContinuous;
    /**
     * Select the Box3D 804557e step, mesh contacts, TOI radius, spherical motor frame
     * and native recording 9.11 with snapshot 12. Leave false for recording 6.9.
     */
    public boolean useCurrentRevision;
    /**
     * Use the full radius target from Box3D 804557e for continuous collisions and mover sweeps.
     * This Java-specific recording option is fixed when the world is created.
     */
    public boolean useFullTOIRadius;
    /**
     * Retain all nearby mesh and height-field triangles for each contact. Set to
     * true before creating a world to extend Box3D's default 512-triangle limit.
     * This Java-specific setting is fixed for the lifetime of the world.
     */
    public boolean enableDynamicMeshContacts;
    /**
     * Use the 804557e mesh pipeline with neighbor filtering and up to eight manifolds per contact.
     * This also enables the dynamically sized triangle query.
     */
    public boolean enableMeshGhostFiltering;
    /**
     * Limit solver tasks to the available work on each step. Other stages keep the configured
     * worker count. Disabled by default to preserve the original scheduler callbacks.
     */
    public boolean enableAdaptiveSolverWorkers;
    /**
     * Drive synchronous steps through the staged task scheduler from Box3D 804557e.
     * Pull steps always use this scheduler.
     */
    public boolean enableStagedStep;
    /**
     * Optional typed enqueue hook. Setting this enables staged steps and takes precedence
     * over the legacy string callback. The finish hook is optional with this callback.
     */
    public b3EnqueueTypedTaskCallback enqueueTypedTask;
    public int workerCount;
    public b3EnqueueTaskCallback enqueueTask;
    public b3FinishTaskCallback finishTask;
    public Object userTaskContext;
    public Object userData;
    public b3CreateDebugShapeCallback createDebugShape;
    public b3DestroyDebugShapeCallback destroyDebugShape;
    public Object userDebugShapeContext;
    public b3Capacity capacity = new b3Capacity();
    public int internalValue;

    /**
     * Installs an owner-neutral Java scheduler through the native-shaped callbacks.
     *
     * @param scheduler scheduler that owns task execution and joining
     */
    public void setTaskScheduler(B3TaskScheduler scheduler) {
        if (scheduler == null) {
            throw new NullPointerException("scheduler");
        }
        int count = scheduler.workerCount();
        if (count < 1 || count > B3.B3_MAX_WORKERS) {
            throw new IllegalArgumentException(
                    "scheduler workerCount must be in [1, " + B3.B3_MAX_WORKERS + "]");
        }
        workerCount = count;
        enqueueTask = (b3TaskCallback task, Object taskContext, Object userContext,
                String taskName) -> ((B3TaskScheduler) userContext)
                        .enqueue(task, taskContext, taskName);
        finishTask = (Object taskHandle, Object userContext) -> ((B3TaskScheduler) userContext)
                .finish(taskHandle);
        userTaskContext = scheduler;
    }
}
