package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.TreeBenchmark;
import org.junit.jupiter.api.Test;

final class TreeBenchmarkSampleBehaviorTest {
    @Test
    void queryOnlySceneExposesTheCompleteControlAndOverlayModel() {
        try (SampleScene scene = TreeBenchmark.createScene()) {
            assertEquals(0, scene.result().bodyCount);
            assertEquals(0, scene.result().shapeCount);
            org.junit.jupiter.api.Assertions.assertTrue(B3.b3IsValidAABB(scene.viewBounds()));
            assertEquals(12, scene.controls().size());
            OverlayCount count = draw(scene);
            assertEquals(3 + 288 * 12, count.lines);
            assertEquals(0, count.spheres);
            assertEquals(0, count.points);

            scene.controls().get(2).activate();
            scene.controls().get(3).activate();
            scene.controls().get(4).activate();
            scene.step();
            count = draw(scene);
            assertEquals(3 + 288 * 12 + 1 + 12, count.lines);
            assertEquals(1, count.spheres);
            assertEquals(1, count.points);

            scene.controls().get(1).activate();
            scene.controls().get(0).adjust(1);
            assertEquals("bounds02", scene.controls().get(0).valueLabel());
            assertEquals(0, scene.result().bodyCount);
        }
    }

    private static OverlayCount draw(SampleScene scene) {
        OverlayCount count = new OverlayCount();
        scene.overlay().draw(count);
        return count;
    }

    private static final class OverlayCount implements SampleOverlay.Sink {
        int lines;
        int spheres;
        int points;

        @Override
        public void capsule(b3WorldTransform t, b3Capsule s, int c) {
        }

        @Override
        public void sphere(b3WorldTransform t, b3Sphere s, int c) {
            ++spheres;
        }

        @Override
        public void hull(b3WorldTransform t, b3HullData h, int c) {
        }

        @Override
        public void triangle(b3WorldTransform t, b3Triangle s, int c) {
        }

        @Override
        public void line(b3Pos a, b3Pos b, int c) {
            ++lines;
        }

        @Override
        public void point(b3Pos p, float size, int c) {
            ++points;
        }
    }
}
