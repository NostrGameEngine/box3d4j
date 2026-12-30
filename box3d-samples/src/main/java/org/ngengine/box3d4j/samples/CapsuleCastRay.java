package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Capsule Cast Ray.
 */
public final class CapsuleCastRay {
    private CapsuleCastRay() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionQuerySampleSupport.createScene(
                CollisionQuerySampleSupport.Kind.CAPSULE_CAST_RAY, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionQuerySampleSupport.run(
                CollisionQuerySampleSupport.Kind.CAPSULE_CAST_RAY, steps);
    }
}
