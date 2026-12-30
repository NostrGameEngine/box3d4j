package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Triangle vs Capsule.
 */
public final class TriangleAndCapsule {
    private TriangleAndCapsule() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.TRIANGLE_CAPSULE, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.TRIANGLE_CAPSULE, steps);
    }
}
