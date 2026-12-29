package org.box3d4j;

import static org.box3d4j.samples.DeterminismScenes.Scenario.MESH_DROP;
import static org.box3d4j.samples.DeterminismScenes.Scenario.QUERY_SPAWN;
import static org.box3d4j.samples.DeterminismScenes.Scenario.WAVE_PILE;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.box3d4j.samples.DeterminismScenes;
import org.junit.jupiter.api.Test;

/**
 * Exact single-precision goldens from current native test_determinism.c, for every worker count.
 */
final class CurrentDeterminismTest {
    @Test
    void WavePileTest() {
        check(WAVE_PILE, 272, 0x266f83b0, 0, 0);
    }

    @Test
    void QuerySpawnTest() {
        check(QUERY_SPAWN, 242, 0xf3ad9ba6, 59, 0xe3271f3d);
    }

    @Test
    void MeshDropTest() {
        check(MESH_DROP, 226, 0xd2ff069d, 0, 0);
    }

    private static void check(DeterminismScenes.Scenario scenario, int sleepStep, int hash,
            int queryHits, int queryHash) {
        for (int workers = 1; workers <= 5; ++workers) {
            DeterminismScenes.Result result = DeterminismScenes.runUntilSleep(scenario, workers, 500);
            String context = scenario + " workers=" + workers;
            assertTrue(result.done, context);
            assertEquals(sleepStep, result.sleepStep, context);
            assertEquals(sleepStep + 1, result.steps, context);
            assertEquals(Integer.toUnsignedString(hash, 16),
                    Integer.toUnsignedString(result.hash, 16), context);
            assertEquals(queryHits, result.queryHitCount, context);
            assertEquals(Integer.toUnsignedString(queryHash, 16),
                    Integer.toUnsignedString(result.queryHash, 16), context);
            assertEquals(0, result.sample.awakeBodyCount, context);
        }
    }
}
