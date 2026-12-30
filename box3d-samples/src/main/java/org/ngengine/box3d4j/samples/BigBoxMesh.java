package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Mesh / Big Box.
 */
public final class BigBoxMesh {
    private BigBoxMesh() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BoxMeshSampleSupport.createScene(BoxMeshSampleSupport.Kind.BIG_BOX, hooks);
    }

    public static SampleResult run(int steps) {
        return BoxMeshSampleSupport.run(BoxMeshSampleSupport.Kind.BIG_BOX, steps);
    }
}
