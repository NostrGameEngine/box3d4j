package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3GetStallThreshold;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.ngengine.box3d4j.samples.BounceHouse;
import org.ngengine.box3d4j.samples.BulletVersusStack;
import org.ngengine.box3d4j.samples.HumpMesh;
import org.ngengine.box3d4j.samples.IsFast;
import org.ngengine.box3d4j.samples.MeshDrop;
import org.ngengine.box3d4j.samples.MeshDropUnitTest;
import org.ngengine.box3d4j.samples.NeedleMesh;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SpinningStick;
import org.ngengine.box3d4j.samples.Stall;
import org.junit.jupiter.api.Test;

final class ContinuousSampleBehaviorTest {
    @Test
    void simpleCcdScenesExposeTheUpstreamWorlds() {
        assertCounts(BounceHouse.createScene(), 3, 6);
        assertCounts(SpinningStick.createScene(), 3, 3);
        assertCounts(BulletVersusStack.createScene(), 12, 12);
        assertCounts(NeedleMesh.createScene(), 2, 5);
        assertCounts(HumpMesh.createScene(), 3, 3);
        assertCounts(IsFast.createScene(), 4, 4);
        assertCounts(Stall.createScene(), 3, 3);
    }

    @Test
    void bulletAndStallLaunchControlsReplaceTheirBullet() {
        try (SampleScene scene = BulletVersusStack.createScene()) {
            assertEquals(12, b3World_GetCounters(scene.worldId()).bodyCount);
            action(scene.controls(), "launch").activate();
            assertEquals(13, b3World_GetCounters(scene.worldId()).bodyCount);
            b3BodyId first = copy(scene.focusBody());
            action(scene.controls(), "launch").activate();
            assertFalse(b3Body_IsValid(first));
            assertEquals(13, b3World_GetCounters(scene.worldId()).bodyCount);
        }

        float threshold = b3GetStallThreshold();
        try (SampleScene scene = Stall.createScene()) {
            assertEquals(0.001f, b3GetStallThreshold());
            action(scene.controls(), "launch").activate();
            assertEquals(3, b3World_GetCounters(scene.worldId()).bodyCount);
        }
        assertEquals(threshold, b3GetStallThreshold());
    }

    @Test
    void meshDropControlsRebuildTheExactFixture() {
        try (SampleScene scene = MeshDrop.createScene()) {
            assertEquals(1025, b3World_GetCounters(scene.worldId()).bodyCount);
            assertEquals(1029, b3World_GetCounters(scene.worldId()).shapeCount);
            SampleControl type = control(scene.controls(), "type");
            type.adjust(1);
            assertEquals("capsule", type.valueLabel());
            assertEquals(1025, b3World_GetCounters(scene.worldId()).bodyCount);
            SampleControl amplitude = control(scene.controls(), "amplitude");
            amplitude.adjust(1);
            assertEquals("0.6", amplitude.valueLabel());
            assertEquals(1025, b3World_GetCounters(scene.worldId()).bodyCount);
            control(scene.controls(), "auto-generate").activate();
            assertTrue(control(scene.controls(), "auto-generate").isEnabled());
        }
    }

    @Test
    void meshDropUnitFixtureUsesThePinnedStabilitySeed() {
        assertCounts(MeshDropUnitTest.createScene(), 1025, 1025);
    }

    private static void assertCounts(SampleScene scene, int bodies, int shapes) {
        try (SampleScene closeable = scene) {
            b3Counters counters = b3World_GetCounters(closeable.worldId());
            assertEquals(bodies, counters.bodyCount);
            assertEquals(shapes, counters.shapeCount);
            closeable.step();
            assertTrue(Double.isFinite(closeable.result().position.x));
        }
    }

    private static SampleControl action(List<SampleControl> controls, String id) {
        SampleControl result = control(controls, id);
        assertEquals(SampleControl.Kind.ACTION, result.kind);
        return result;
    }

    private static SampleControl control(List<SampleControl> controls, String id) {
        return controls.stream().filter(value -> id.equals(value.id)).findFirst().orElseThrow();
    }

    private static b3BodyId copy(b3BodyId id) {
        return new b3BodyId(id.index1, id.world0, id.generation);
    }
}
