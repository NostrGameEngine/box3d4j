package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.TinyPyramid;
import org.junit.jupiter.api.Test;

final class PersistentSolverBodyStoreTest {
    @Test
    void simdStoreGrowsOnceAndIsReusedBySteadyStateSteps() {
        try (SampleScene scene = TinyPyramid.createScene()) {
            scene.step();
            boolean simd = B3SolverDiagnostics.backendId().equals("simd");
            assertEquals(simd, B3SolverDiagnostics.usedPersistentBodyStore(scene.worldId()));

            int firstGeneration = B3SolverDiagnostics.bodyStoreGeneration(scene.worldId());
            if (simd) {
                assertTrue(firstGeneration > 0);
            }

            scene.step();
            assertEquals(firstGeneration,
                    B3SolverDiagnostics.bodyStoreGeneration(scene.worldId()),
                    "steady-state steps must reuse the primitive arrays");
        }
    }
}
