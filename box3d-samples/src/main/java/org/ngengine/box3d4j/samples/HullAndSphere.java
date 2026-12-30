package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Hull vs Sphere.
 */
public final class HullAndSphere {
    private HullAndSphere() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.HULL_SPHERE, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.HULL_SPHERE, steps);
    }
}
