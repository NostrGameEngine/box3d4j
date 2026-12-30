package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Time of Impact.
 */
public final class TimeOfImpact {
    private TimeOfImpact() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionQuerySampleSupport.createScene(
                CollisionQuerySampleSupport.Kind.TIME_OF_IMPACT, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionQuerySampleSupport.run(
                CollisionQuerySampleSupport.Kind.TIME_OF_IMPACT, steps);
    }
}
