package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Ragdoll / Mesh.
 */
public final class RagdollMesh {
    private RagdollMesh() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return RagdollSampleSupport.createScene(RagdollSampleSupport.Kind.MESH, hooks);
    }

    public static SampleResult run(int steps) {
        return RagdollSampleSupport.run(RagdollSampleSupport.Kind.MESH, steps);
    }
}
