package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.ngengine.box3d4j.samples.RagdollBox;
import org.ngengine.box3d4j.samples.RagdollIncline;
import org.ngengine.box3d4j.samples.RagdollMesh;
import org.ngengine.box3d4j.samples.RagdollPile;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleResult;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class RagdollSampleBehaviorTest {
    @Test
    void activeRagdollScenesExposeUpstreamBodiesShapesJointsAndControls() {
        List<SampleScene> scenes = List.of(RagdollBox.createScene(),
                RagdollMesh.createScene(), RagdollPile.createScene(),
                RagdollIncline.createScene());
        int[][] expected = { { 13, 15, 14, 4 }, { 25, 19, 26, 4 },
                { 97, 113, 112, 0 }, { 14, 16, 14, 0 } };
        try {
            for (int i = 0; i < scenes.size(); ++i) {
                try (SampleScene scene = scenes.get(i)) {
                    b3Counters c = b3World_GetCounters(scene.worldId());
                    assertEquals(expected[i][0], c.bodyCount, scene.name());
                    assertEquals(expected[i][1], c.shapeCount, scene.name());
                    assertEquals(expected[i][2], c.jointCount, scene.name());
                    assertEquals(expected[i][3], scene.controls().size(), scene.name());
                    assertTrue(b3Body_IsValid(scene.focusBody()));
                }
            }
        } finally {
            scenes.forEach(SampleScene::close);
        }
    }

    @Test
    void controlsUpdateEveryJointAndRespawnThePinnedFixture() {
        try (SampleScene scene = RagdollBox.createScene()) {
            control(scene, "joint-friction").adjust(1);
            control(scene, "hertz").adjust(5);
            control(scene, "damping").adjust(1);
            assertEquals("6", control(scene, "joint-friction").valueLabel());
            assertEquals("1.5", control(scene, "hertz").valueLabel());
            assertEquals("0.8", control(scene, "damping").valueLabel());
            control(scene, "respawn").activate();
            assertEquals(13, b3World_GetCounters(scene.worldId()).bodyCount);
            assertEquals(14, b3World_GetCounters(scene.worldId()).jointCount);
            assertTrue(b3Body_IsValid(scene.focusBody()));
        }
        try (SampleScene scene = RagdollMesh.createScene()) {
            control(scene, "respawn").activate();
            assertEquals(37, b3World_GetCounters(scene.worldId()).bodyCount,
                    "upstream respawn retains the first kinematic anchor set");
            assertEquals(19, b3World_GetCounters(scene.worldId()).shapeCount);
            assertEquals(26, b3World_GetCounters(scene.worldId()).jointCount);
        }
    }

    @Test
    void inclineRunsPastTheTwoSecondMotorTransitionWithFiniteState() {
        try (SampleScene scene = RagdollIncline.createScene()) {
            for (int i = 0; i < 123; ++i) {
                scene.step();
            }
            SampleResult result = scene.result();
            assertEquals(14, result.bodyCount);
            assertEquals(16, result.shapeCount);
            assertEquals(14, result.jointCount);
            assertTrue(Double.isFinite(result.position.x));
            assertTrue(Double.isFinite(result.position.y));
            assertTrue(Double.isFinite(result.position.z));
        }
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
    }
}
