package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.ngengine.box3d4j.samples.BenchmarkCandyCups;
import org.ngengine.box3d4j.samples.BenchmarkFallingBoxes;
import org.ngengine.box3d4j.samples.BenchmarkJointGrid;
import org.ngengine.box3d4j.samples.BenchmarkLargePyramid;
import org.ngengine.box3d4j.samples.BenchmarkManyPyramids;
import org.ngengine.box3d4j.samples.BenchmarkWidePyramid;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class BenchmarkStackingSampleBehaviorTest {
    @Test
    void releaseSizeBenchmarkFixturesExposeThePinnedTopology() {
        List<SampleScene> scenes = List.of(
                BenchmarkLargePyramid.createScene(), BenchmarkWidePyramid.createScene(),
                BenchmarkManyPyramids.createScene(), BenchmarkJointGrid.createScene(),
                BenchmarkFallingBoxes.createScene(), BenchmarkCandyCups.createScene());
        int[][] expected = {
                { 5051, 5051, 0 }, { 1241, 1241, 0 }, { 10781, 10781, 0 },
                { 10000, 10000, 19800 }, { 3201, 3201, 0 }, { 4097, 4097, 0 }
        };
        for (int i = 0; i < scenes.size(); ++i) {
            try (SampleScene scene = scenes.get(i)) {
                b3Counters counters = b3World_GetCounters(scene.worldId());
                assertEquals(expected[i][0], counters.bodyCount, scene.name());
                assertEquals(expected[i][1], counters.shapeCount, scene.name());
                assertEquals(expected[i][2], counters.jointCount, scene.name());
                assertTrue(Double.isFinite(scene.result().position.x), scene.name());
            }
        }
    }
}
