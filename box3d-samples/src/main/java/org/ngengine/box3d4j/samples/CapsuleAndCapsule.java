package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Capsule vs Capsule.
 */
public final class CapsuleAndCapsule {
    private CapsuleAndCapsule() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.CAPSULE_CAPSULE, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.CAPSULE_CAPSULE, steps);
    }
}
