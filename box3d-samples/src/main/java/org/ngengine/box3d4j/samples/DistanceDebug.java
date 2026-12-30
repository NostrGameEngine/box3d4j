package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Distance Debug.
 */
public final class DistanceDebug {
    private DistanceDebug() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionQuerySampleSupport.createScene(
                CollisionQuerySampleSupport.Kind.DISTANCE_DEBUG, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionQuerySampleSupport.run(
                CollisionQuerySampleSupport.Kind.DISTANCE_DEBUG, steps);
    }
}
