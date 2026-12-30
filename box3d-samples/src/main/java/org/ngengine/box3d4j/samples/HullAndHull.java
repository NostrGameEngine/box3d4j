package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Manifold / Hull vs Hull.
 */
public final class HullAndHull {
    private HullAndHull() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return ManifoldSampleSupport.createScene(ManifoldSampleSupport.Kind.HULL_HULL, hooks);
    }

    public static ManifoldResult run(int steps) {
        return ManifoldSampleSupport.run(ManifoldSampleSupport.Kind.HULL_HULL, steps);
    }
}
