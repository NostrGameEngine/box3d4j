package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3IsDoublePrecision;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.ngengine.box3d4j.samples.FarMeshDrop;
import org.ngengine.box3d4j.samples.FarPyramid;
import org.ngengine.box3d4j.samples.FarRagdolls;
import org.ngengine.box3d4j.samples.FarStack;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleResult;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class WorldSampleBehaviorTest {
    @Test
    void farScenesExposeTheUpstreamBodyShapeAndJointCounts() {
        List<SampleScene> scenes = List.of(FarStack.createScene(), FarPyramid.createScene(),
                FarRagdolls.createScene(), FarMeshDrop.createScene());
        int[][] expected = { { 7, 7, 0 }, { 821, 821, 0 },
                { 241, 281, 280 }, { 401, 401, 0 } };
        try {
            for (int i = 0; i < scenes.size(); ++i) {
                try (SampleScene scene = scenes.get(i)) {
                    b3Counters counters = b3World_GetCounters(scene.worldId());
                    assertEquals(expected[i][0], counters.bodyCount, scene.name());
                    assertEquals(expected[i][1], counters.shapeCount, scene.name());
                    assertEquals(expected[i][2], counters.jointCount, scene.name());
                    assertTrue(b3Body_IsValid(scene.focusBody()), scene.name());
                    scene.step();
                    SampleResult result = scene.result();
                    assertTrue(Double.isFinite(result.position.x), scene.name());
                    assertTrue(Double.isFinite(result.position.y), scene.name());
                    assertTrue(Double.isFinite(result.position.z), scene.name());
                }
            }
        } finally {
            scenes.forEach(SampleScene::close);
        }
    }

    @Test
    void farStackPresetsRecreateTheWorldAtEveryPinnedOffset() {
        try (SampleScene scene = FarStack.createScene()) {
            assertEquals(Boolean.getBoolean("box3d4j.test.mixedPrecision"), b3IsDoublePrecision());
            assertEquals(5, scene.controls().size());
            int previousGeneration = scene.worldId().generation;
            String[] ids = { "10km", "100km", "1000km", "10000km", "origin" };
            float[] x = { 10_000.0f, 100_000.0f, 1_000_000.0f, 10_000_000.0f, 0.0f };
            for (int i = 0; i < ids.length; ++i) {
                control(scene, ids[i]).activate();
                assertNotEquals(previousGeneration, scene.worldId().generation);
                previousGeneration = scene.worldId().generation;
                assertEquals(7, b3World_GetCounters(scene.worldId()).bodyCount);
                assertEquals(x[i], b3Body_GetPosition(scene.focusBody()).x,
                        Math.max(0.03f, Math.ulp(x[i])));
                assertTrue(b3Body_IsValid(scene.focusBody()));
            }
        }
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
    }
}
