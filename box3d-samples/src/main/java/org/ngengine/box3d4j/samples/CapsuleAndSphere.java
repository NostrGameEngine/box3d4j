package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Capsule vs Sphere.
 */
public final class CapsuleAndSphere {
    private CapsuleAndSphere() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.CAPSULE_SPHERE, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.CAPSULE_SPHERE, steps);
    }
}
