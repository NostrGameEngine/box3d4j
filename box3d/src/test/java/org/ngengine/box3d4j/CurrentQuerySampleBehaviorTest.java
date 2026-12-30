package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.samples.EncroachCast;
import org.ngengine.box3d4j.samples.Hull2D;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Interactive query-only samples retain the native controls and visible query results.
 */
final class CurrentQuerySampleBehaviorTest {
    @Test
    void encroachmentControlChangesTheNativeNearSurfaceCast() {
        try (SampleScene scene = EncroachCast.createScene()) {
            Capture capture = draw(scene);
            assertEquals(3, capture.hulls);
            assertTrue(capture.text.get(0).startsWith("hit = false"));
            control(scene, "encroach").activate();
            scene.step();
            capture = draw(scene);
            assertTrue(capture.text.get(0).startsWith("hit = true, fraction = 0.000"));
            assertEquals(1, capture.points);
            assertEquals(0, b3World_GetCounters(scene.worldId()).bodyCount);
            assertTrue(scene.viewBounds().upperBound.x >= 5);
        }
    }

    @Test
    void hullSourcesRunWeldingAndSimplificationWithoutCreatingBodies() {
        try (SampleScene scene = Hull2D.createScene()) {
            control(scene, "source").adjust(1);
            scene.step();
            Capture circle = draw(scene);
            assertEquals("input = 20, hull = 20, simplified = 6", circle.text.get(0));
            assertEquals(26, circle.lines);
            control(scene, "labels").activate();
            scene.step();
            assertEquals(1, draw(scene).text.size());
            control(scene, "source").adjust(1);
            scene.step();
            Capture sliver = draw(scene);
            assertEquals("input = 5, hull = 3, simplified = 3", sliver.text.get(0));
            assertEquals(6, sliver.lines);
            assertEquals(0, b3World_GetCounters(scene.worldId()).bodyCount);
        }
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(c -> c.id.equals(id)).findFirst().orElseThrow();
    }

    private static Capture draw(SampleScene scene) {
        Capture result = new Capture();
        scene.overlay().draw(result);
        return result;
    }

    private static final class Capture implements SampleOverlay.Sink {
        final List<String> text = new ArrayList<>();
        int hulls;
        int points;
        int lines;

        public void capsule(b3WorldTransform transform, b3Capsule capsule, int color) {
        }

        public void sphere(b3WorldTransform transform, b3Sphere sphere, int color) {
        }

        public void hull(b3WorldTransform transform, b3HullData hull, int color) {
            ++hulls;
        }

        public void triangle(b3WorldTransform transform, b3Triangle triangle, int color) {
        }

        public void line(b3Pos from, b3Pos to, int color) {
            ++lines;
        }

        public void point(b3Pos position, float size, int color) {
            ++points;
        }

        public void text(b3Pos position, String value, int color) {
            text.add(value);
        }
    }
}
