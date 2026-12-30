package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Shape Cast Debug.
 */
public final class ShapeCastDebug {
    private ShapeCastDebug() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionQuerySampleSupport.createScene(
                CollisionQuerySampleSupport.Kind.SHAPE_CAST_DEBUG, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionQuerySampleSupport.run(
                CollisionQuerySampleSupport.Kind.SHAPE_CAST_DEBUG, steps);
    }
}
