package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Mesh / Box.
 */
public final class BoxMesh {
    private BoxMesh() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return BoxMeshSampleSupport.createScene(BoxMeshSampleSupport.Kind.BOX, hooks);
    }

    public static SampleResult run(int steps) {
        return BoxMeshSampleSupport.run(BoxMeshSampleSupport.Kind.BOX, steps);
    }
}
