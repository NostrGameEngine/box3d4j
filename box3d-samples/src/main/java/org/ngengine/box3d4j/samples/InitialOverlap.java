package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Initial Overlap.
 */
public final class InitialOverlap {
    private InitialOverlap() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionWorldSampleSupport.createScene(
                CollisionWorldSampleSupport.Kind.INITIAL_OVERLAP, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionWorldSampleSupport.run(CollisionWorldSampleSupport.Kind.INITIAL_OVERLAP, steps);
    }
}
