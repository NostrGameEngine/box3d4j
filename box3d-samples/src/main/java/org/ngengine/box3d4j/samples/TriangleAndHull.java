package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Triangle vs Hull.
 */
public final class TriangleAndHull {
    private TriangleAndHull() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.TRIANGLE_HULL, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.TRIANGLE_HULL, steps);
    }
}
