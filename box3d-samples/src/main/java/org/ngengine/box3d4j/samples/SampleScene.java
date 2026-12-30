package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_GetBounds;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_Step;

import java.util.Collections;
import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Counters;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Live world shared by the headless sample runner and graphical debugger.
 */
public final class SampleScene implements AutoCloseable {
    private final String name;
    private final b3WorldId worldId;
    private final b3BodyId focusBody;
    private final StepHook beforeStep;
    private final StepHook afterStep;
    private final boolean advancesWorld;
    private final List<SampleControl> controls;
    private final CloseHook closeHook;
    private final SampleOverlay overlay;
    private final BoundsHook viewBounds;
    private final float timeStep;
    private final int subSteps;
    private boolean closed;

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody) {
        this(name, worldId, focusBody, null, null, Collections.emptyList(), true);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep) {
        this(name, worldId, focusBody, beforeStep, null, Collections.emptyList(), true);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep,
            List<SampleControl> controls) {
        this(name, worldId, focusBody, beforeStep, null, controls, true);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep,
            StepHook afterStep, List<SampleControl> controls) {
        this(name, worldId, focusBody, beforeStep, afterStep, controls, true);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep,
            StepHook afterStep, List<SampleControl> controls, boolean advancesWorld) {
        this(name, worldId, focusBody, beforeStep, afterStep, controls, advancesWorld, null);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep,
            StepHook afterStep, List<SampleControl> controls, boolean advancesWorld,
            CloseHook closeHook) {
        this(name, worldId, focusBody, beforeStep, afterStep, controls, advancesWorld,
                closeHook, SampleOverlay.EMPTY);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep,
            StepHook afterStep, List<SampleControl> controls, boolean advancesWorld,
            CloseHook closeHook, SampleOverlay overlay) {
        this(name, worldId, focusBody, beforeStep, afterStep, controls, advancesWorld,
                closeHook, overlay, null);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep,
            StepHook afterStep, List<SampleControl> controls, boolean advancesWorld,
            CloseHook closeHook, SampleOverlay overlay, BoundsHook viewBounds) {
        this(name, worldId, focusBody, beforeStep, afterStep, controls, advancesWorld, closeHook, overlay,
                viewBounds, 1.0f / 60.0f, 4);
    }

    SampleScene(String name, b3WorldId worldId, b3BodyId focusBody, StepHook beforeStep,
            StepHook afterStep, List<SampleControl> controls, boolean advancesWorld,
            CloseHook closeHook, SampleOverlay overlay, BoundsHook viewBounds, float timeStep, int subSteps) {
        this.timeStep = timeStep;
        this.subSteps = subSteps;
        this.name = name;
        this.worldId = worldId;
        this.focusBody = focusBody;
        this.beforeStep = beforeStep;
        this.afterStep = afterStep;
        this.advancesWorld = advancesWorld;
        this.controls = List.copyOf(controls);
        this.closeHook = closeHook;
        this.overlay = overlay == null ? SampleOverlay.EMPTY : overlay;
        this.viewBounds = viewBounds;
    }

    public String name() {
        return name;
    }

    public b3WorldId worldId() {
        return worldId;
    }

    public b3BodyId focusBody() {
        return focusBody;
    }

    public List<SampleControl> controls() {
        return controls;
    }

    public SampleOverlay overlay() {
        return overlay;
    }

    /**
     * Bounds used for camera fitting when a query-only sample has no world shapes.
     */
    public b3AABB viewBounds() {
        b3AABB bounds = viewBounds == null ? b3World_GetBounds(worldId) : viewBounds.invoke();
        return bounds == null ? new b3AABB() : bounds.copy();
    }

    /**
     * Default physics step in seconds for the sample and debugger.
     */
    public float timeStep() {
        return timeStep;
    }

    /**
     * Solver substeps per default physics step.
     */
    public int subSteps() {
        return subSteps;
    }

    public void step() {
        step(timeStep, subSteps);
    }

    public void step(float timeStep, int subSteps) {
        if (closed) {
            throw new IllegalStateException("sample scene is closed");
        }
        if (beforeStep != null) {
            beforeStep.invoke(timeStep);
        }
        if (advancesWorld) {
            b3World_Step(worldId, timeStep, subSteps);
        }
        if (afterStep != null) {
            afterStep.invoke(timeStep);
        }
    }

    public SampleResult result() {
        if (closed) {
            throw new IllegalStateException("sample scene is closed");
        }
        b3Counters counters = b3World_GetCounters(worldId);
        b3Pos position = b3Body_IsValid(focusBody) ? b3Body_GetPosition(focusBody) : new b3Pos();
        b3Vec3 velocity = b3Body_IsValid(focusBody) ? b3Body_GetLinearVelocity(focusBody) : new b3Vec3();
        return new SampleResult(name, counters.bodyCount, counters.shapeCount, counters.contactCount,
                counters.jointCount, b3World_GetAwakeBodyCount(worldId), position, velocity);
    }

    @Override
    public void close() {
        if (!closed) {
            try {
                if (closeHook != null) {
                    closeHook.invoke();
                }
            } finally {
                b3DestroyWorld(worldId);
                closed = true;
            }
        }
    }

    @FunctionalInterface
    interface StepHook {
        void invoke(float timeStep);
    }

    @FunctionalInterface
    interface CloseHook {
        void invoke();
    }

    @FunctionalInterface
    interface BoundsHook {
        b3AABB invoke();
    }
}
