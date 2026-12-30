package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetName;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.BenchmarkConvexPile;
import org.ngengine.box3d4j.samples.GyroscopicPrecession;
import org.ngengine.box3d4j.samples.IssueSBoxGhostCollisions;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class CurrentUpstreamSampleBehaviorTest {
    @Test
    void gyroscopicPrecessionCreatesTheUpstreamTopGrid() {
        try (SampleScene scene = GyroscopicPrecession.createScene()) {
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertEquals(65, counters.bodyCount);
            assertEquals(65, counters.shapeCount);
            assertEquals(0, counters.jointCount);
            b3Vec3 angular = b3Body_GetAngularVelocity(scene.focusBody());
            assertEquals(75.0f, b3Length(angular), 1.0e-4f);
            scene.step();
            assertTrue(Double.isFinite(b3Body_GetPosition(scene.focusBody()).y));
        }
    }

    @Test
    void sBoxGhostCollisionFixtureBuildsTwoChunksAndInteractiveController() {
        try (SampleScene scene = IssueSBoxGhostCollisions.createScene()) {
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertEquals(3, counters.bodyCount);
            assertEquals(3, counters.shapeCount);
            assertEquals(3, scene.controls().size());
            assertEquals("350", scene.controls().get(0).valueLabel());
            assertEquals("20", scene.controls().get(1).valueLabel());
            assertEquals("character", b3Body_GetName(scene.focusBody()));
            for (int i = 0; i < 30; ++i) {
                scene.step();
            }
            b3Vec3 velocity = b3Body_GetLinearVelocity(scene.focusBody());
            assertTrue(Float.isFinite(velocity.x));
            assertTrue(Float.isFinite(velocity.y));
            assertTrue(Float.isFinite(velocity.z));
        }
    }

    @Test
    void convexPilePinsReleaseScaleAndDeterministicFixtureSize() {
        assertEquals(8, BenchmarkConvexPile.COUNT_X);
        assertEquals(8, BenchmarkConvexPile.COUNT_Z);
        assertEquals(80, BenchmarkConvexPile.LAYERS);
        assertEquals(32, BenchmarkConvexPile.POINT_COUNT);
    }
}
