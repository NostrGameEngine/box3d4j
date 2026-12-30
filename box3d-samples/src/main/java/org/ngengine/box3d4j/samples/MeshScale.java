package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Collision / Mesh Scale.
 */
public final class MeshScale {
    private MeshScale() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return CollisionWorldSampleSupport.createScene(
                CollisionWorldSampleSupport.Kind.MESH_SCALE, hooks);
    }

    public static SampleResult run(int steps) {
        return CollisionWorldSampleSupport.run(CollisionWorldSampleSupport.Kind.MESH_SCALE, steps);
    }
}
