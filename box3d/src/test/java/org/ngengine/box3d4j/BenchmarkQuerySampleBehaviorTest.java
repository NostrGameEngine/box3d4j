package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.BenchmarkExplosion;
import org.ngengine.box3d4j.samples.BenchmarkHeightField;
import org.ngengine.box3d4j.samples.BenchmarkHull;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class BenchmarkQuerySampleBehaviorTest {
    @Test
    void explosionRetainsThePinnedReleaseGridAndLiveAction() {
        try (SampleScene scene = BenchmarkExplosion.createScene()) {
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertEquals(1090, counters.bodyCount);
            assertEquals(1094, counters.shapeCount);
            assertEquals(2, scene.controls().size());
            scene.controls().get(0).adjust(1);
            assertEquals("1050", scene.controls().get(0).valueLabel());
            scene.controls().get(1).activate();
            scene.step();
            assertTrue(b3LengthSquared(b3Body_GetLinearVelocity(scene.focusBody())) > 0.0f);
        }
    }

    @Test
    void heightFieldExecutesTheReleaseDensityCastCurtain() {
        try (SampleScene scene = BenchmarkHeightField.createScene()) {
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertEquals(1, counters.bodyCount);
            assertEquals(1, counters.shapeCount);
            assertEquals(1, scene.controls().size());
            scene.step();
            scene.controls().get(0).adjust(-1);
            assertEquals("0.0", scene.controls().get(0).valueLabel());
            scene.step();
        }
    }

    @Test
    void hullBenchmarkUsesTheCaptured64PointFixtureAndOverlay() {
        try (SampleScene scene = BenchmarkHull.createScene()) {
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertEquals(0, counters.bodyCount);
            assertEquals(0, counters.shapeCount);
            scene.step();
            int[] hulls = { 0 };
            scene.overlay().draw(new SampleOverlay.Sink() {
                @Override
                public void capsule(b3WorldTransform t, b3Capsule s, int c) {
                }

                @Override
                public void sphere(b3WorldTransform t, b3Sphere s, int c) {
                }

                @Override
                public void hull(b3WorldTransform t, b3HullData h, int c) {
                    ++hulls[0];
                }

                @Override
                public void triangle(b3WorldTransform t, b3Triangle s, int c) {
                }

                @Override
                public void line(b3Pos a, b3Pos b, int c) {
                }

                @Override
                public void point(b3Pos p, float size, int c) {
                }
            });
            assertEquals(2, hulls[0]);
        }
    }
}
