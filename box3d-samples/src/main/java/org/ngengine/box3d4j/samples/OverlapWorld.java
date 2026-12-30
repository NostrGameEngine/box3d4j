package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Overlap World.
 */
public final class OverlapWorld {
    private OverlapWorld() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionWorldSampleSupport.createScene(
                CollisionWorldSampleSupport.Kind.OVERLAP_WORLD, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionWorldSampleSupport.run(CollisionWorldSampleSupport.Kind.OVERLAP_WORLD, steps);
    }
}
