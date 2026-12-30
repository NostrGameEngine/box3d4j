package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.FallingRagdolls;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class DeterminismSampleBehaviorTest {
    @Test
    void fixtureHasThePinnedGridTorusHumanAndJointCounts() {
        try (SampleScene scene = FallingRagdolls.createScene()) {
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertEquals(100, counters.bodyCount);
            assertEquals(120, counters.shapeCount);
            assertEquals(112, counters.jointCount);
            assertEquals(0, scene.controls().size());
            assertTrue(b3Body_IsValid(scene.focusBody()));
        }
    }

    @Test
    void finalTransformHashIsDeterministicAcrossOwnedWorkerCounts() {
        FallingRagdolls.Result serial = FallingRagdolls.runUntilSleep(1, 2400);
        FallingRagdolls.Result parallel = FallingRagdolls.runUntilSleep(4, 2400);
        assertTrue(serial.done);
        assertTrue(parallel.done);
        assertEquals(0, serial.sample.awakeBodyCount);
        assertEquals(0, parallel.sample.awakeBodyCount);
        assertEquals(serial.sleepStep, parallel.sleepStep);
        assertEquals(serial.hash, parallel.hash);
    }
}
