package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Shape Cast.
 */
public final class ShapeCast {
    private ShapeCast() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionWorldSampleSupport.createScene(
                CollisionWorldSampleSupport.Kind.SHAPE_CAST, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionWorldSampleSupport.run(CollisionWorldSampleSupport.Kind.SHAPE_CAST, steps);
    }
}
