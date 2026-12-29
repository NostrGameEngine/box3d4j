package org.box3d4j.samples;

import org.box3d4j.B3TaskScheduler;
import org.box3d4j.b3CreateDebugShapeCallback;
import org.box3d4j.b3DestroyDebugShapeCallback;
import org.box3d4j.b3WorldDef;

/** Optional viewer hooks installed before a sample world is created. */
public final class WorldDebugHooks {
    public final b3CreateDebugShapeCallback createShape;
    public final b3DestroyDebugShapeCallback destroyShape;
    public final Object context;
    public final B3TaskScheduler taskScheduler;

    public WorldDebugHooks(b3CreateDebugShapeCallback createShape,
                           b3DestroyDebugShapeCallback destroyShape,
                           Object context) {
        this(createShape, destroyShape, context, null);
    }

    public WorldDebugHooks(b3CreateDebugShapeCallback createShape,
                           b3DestroyDebugShapeCallback destroyShape,
                           Object context,
                           B3TaskScheduler taskScheduler) {
        this.createShape = createShape;
        this.destroyShape = destroyShape;
        this.context = context;
        this.taskScheduler = taskScheduler;
    }

    public void applyTo(b3WorldDef worldDef) {
        worldDef.createDebugShape = createShape;
        worldDef.destroyDebugShape = destroyShape;
        worldDef.userDebugShapeContext = context;
        if (taskScheduler != null) worldDef.setTaskScheduler(taskScheduler);
    }
}
