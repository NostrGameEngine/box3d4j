package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Capsule vs Hull.
 */
public final class CapsuleAndHull {
    private CapsuleAndHull() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.CAPSULE_HULL, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.CAPSULE_HULL, steps);
    }
}
