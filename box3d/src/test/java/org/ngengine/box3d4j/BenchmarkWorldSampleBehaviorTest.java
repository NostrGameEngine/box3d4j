package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_IsSleepEnabled;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_IsSleepingEnabled;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.BenchmarkFallingTrees;
import org.ngengine.box3d4j.samples.BenchmarkLargePyramid;
import org.ngengine.box3d4j.samples.BenchmarkManyPyramids;
import org.ngengine.box3d4j.samples.BenchmarkRain;
import org.ngengine.box3d4j.samples.BenchmarkWasher;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class BenchmarkWorldSampleBehaviorTest {
    @Test
    void pyramidBenchmarksKeepTheUpstreamNoSleepConfiguration() {
        try (SampleScene scene = BenchmarkLargePyramid.createScene()) {
            assertEquals(false, b3World_IsSleepingEnabled(scene.worldId()));
            assertEquals(true, b3Body_IsSleepEnabled(scene.focusBody()));
        }
        try (SampleScene scene = BenchmarkManyPyramids.createScene()) {
            assertEquals(true, b3World_IsSleepingEnabled(scene.worldId()));
            assertEquals(false, b3Body_IsSleepEnabled(scene.focusBody()));
        }
    }

    @Test
    void rainUsesTheReleaseGridAndSpawnsTheFirstHumanColumn() {
        try (SampleScene scene = BenchmarkRain.createScene()) {
            assertTopology(scene, 100, 200, 0);
            scene.step();
            assertTopology(scene, 460, 620, 420);
            assertTrue(Double.isFinite(scene.result().position.x));
        }
    }

    @Test
    void fallingTreesUsesThePinnedFiftyBodiesAndTwentyTwoHullsPerTree() {
        try (SampleScene scene = BenchmarkFallingTrees.createScene()) {
            assertTopology(scene, 51, 1101, 0);
            assertEquals(1, scene.controls().size());
            assertEquals("100cm", scene.controls().get(0).valueLabel());

            scene.controls().get(0).adjust(1);
            assertEquals("50cm", scene.controls().get(0).valueLabel());
            assertTopology(scene, 51, 1101, 0);
            assertTrue(Double.isFinite(scene.result().position.z));
        }
    }

    @Test
    void washerRetainsTheReleaseTwentyCubedPayload() {
        try (SampleScene scene = BenchmarkWasher.createScene()) {
            assertTopology(scene, 8002, 8041, 0);
            assertTrue(Double.isFinite(scene.result().position.y));
        }
    }

    private static void assertTopology(SampleScene scene, int bodies, int shapes, int joints) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        assertEquals(bodies, counters.bodyCount, scene.name());
        assertEquals(shapes, counters.shapeCount, scene.name());
        assertEquals(joints, counters.jointCount, scene.name());
    }
}
