package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Long Ray Cast.
 */
public final class LongRayCast {
    private LongRayCast() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionWorldSampleSupport.createScene(
                CollisionWorldSampleSupport.Kind.LONG_RAY_CAST, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionWorldSampleSupport.run(CollisionWorldSampleSupport.Kind.LONG_RAY_CAST, steps);
    }
}
