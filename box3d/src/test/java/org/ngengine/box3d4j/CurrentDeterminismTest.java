package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.samples.DeterminismScenes.Scenario.MESH_DROP;
import static org.ngengine.box3d4j.samples.DeterminismScenes.Scenario.QUERY_SPAWN;
import static org.ngengine.box3d4j.samples.DeterminismScenes.Scenario.WAVE_PILE;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.DeterminismScenes;
import org.junit.jupiter.api.Test;

/**
 * Exact goldens from current native test_determinism.c, for every worker count.
 */
final class CurrentDeterminismTest {
    private static final boolean MIXED = B3.b3IsDoublePrecision();

    @Test
    void WavePileTest() {
        check(WAVE_PILE, MIXED ? 316 : 300, MIXED ? 0x7cb7d931 : 0x3155da54, 0, 0);
    }

    @Test
    void QuerySpawnTest() {
        check(QUERY_SPAWN, 242, MIXED ? 0x489585e6 : 0xf3ad9ba6, 59, MIXED ? 0x5b4429dc : 0xe3271f3d);
    }

    @Test
    void MeshDropTest() {
        check(MESH_DROP, 221, MIXED ? 0x33954b85 : 0xd1421fcf, 0, 0);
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
