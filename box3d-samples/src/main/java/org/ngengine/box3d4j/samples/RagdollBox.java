package org.ngengine.box3d4j.samples;

/**
 * Direct live/headless port of Ragdoll / Box.
 */
public final class RagdollBox {
    private RagdollBox() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        return RagdollSampleSupport.createScene(RagdollSampleSupport.Kind.BOX, hooks);
    }

    public static SampleResult run(int steps) {
        return RagdollSampleSupport.run(RagdollSampleSupport.Kind.BOX, steps);
    }
}
