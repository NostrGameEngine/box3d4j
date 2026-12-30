package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Sphere vs Sphere.
 */
public final class SphereAndSphere {
    private SphereAndSphere() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.SPHERE_SPHERE, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.SPHERE_SPHERE, steps);
    }
}
