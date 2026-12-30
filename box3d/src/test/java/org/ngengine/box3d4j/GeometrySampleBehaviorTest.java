package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.util.List;
import org.ngengine.box3d4j.samples.BoxHullSample;
import org.ngengine.box3d4j.samples.CapsuleMass;
import org.ngengine.box3d4j.samples.HullReduction;
import org.ngengine.box3d4j.samples.HullSample;
import org.ngengine.box3d4j.samples.HullTransformSample;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class GeometrySampleBehaviorTest {
    @Test
    void geometryScenesRemainRendererOwnedAndExposeUpstreamControls() {
        List<SampleScene> scenes = List.of(
                BoxHullSample.createScene(), HullSample.createScene(),
                HullReduction.createScene(), HullTransformSample.createScene(),
                CapsuleMass.createScene());
        int[] controlCounts = { 13, 0, 2, 9, 1 };
        int[] hullCounts = { 2, 1, 1, 2, 2 };
        int[] capsuleCounts = { 0, 0, 0, 0, 1 };
        for (int i = 0; i < scenes.size(); ++i) {
            try (SampleScene scene = scenes.get(i)) {
                assertEquals(0, b3World_GetCounters(scene.worldId()).bodyCount);
                assertEquals(0, b3World_GetCounters(scene.worldId()).shapeCount);
                assertEquals(controlCounts[i], scene.controls().size());
                CounterSink sink = new CounterSink();
                scene.overlay().draw(sink);
                assertEquals(hullCounts[i], sink.hulls);
                assertEquals(capsuleCounts[i], sink.capsules);
                scene.step();
            }
        }
    }

    @Test
    void geometryControlsRebuildLiveData() {
        try (SampleScene scene = BoxHullSample.createScene()) {
            SampleControl scale = control(scene, "sx");
            scale.adjust(1);
            assertEquals("1.1", scale.valueLabel());
            assertOverlay(scene, 2, 0);
        }
        try (SampleScene scene = HullReduction.createScene()) {
            SampleControl type = control(scene, "type");
            assertEquals("Sphere", type.valueLabel());
            type.adjust(-1);
            assertEquals("Box", type.valueLabel());
            control(scene, "count").adjust(1);
            assertOverlay(scene, 1, 0);
        }
        try (SampleScene scene = HullTransformSample.createScene()) {
            control(scene, "sx").adjust(-1);
            control(scene, "ry").adjust(1);
            assertOverlay(scene, 2, 0);
        }
        try (SampleScene scene = CapsuleMass.createScene()) {
            SampleControl sides = control(scene, "sides");
            sides.adjust(-1);
            assertEquals("5", sides.valueLabel());
            assertOverlay(scene, 2, 1);
        }
    }

    private static void assertOverlay(SampleScene scene, int hulls, int capsules) {
        CounterSink sink = new CounterSink();
        scene.overlay().draw(sink);
        assertEquals(hulls, sink.hulls);
        assertEquals(capsules, sink.capsules);
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
    }

    private static final class CounterSink implements SampleOverlay.Sink {
        int capsules;
        int hulls;

        @Override
        public void capsule(b3WorldTransform transform, b3Capsule capsule, int color) {
            assertNotNull(transform);
            assertNotNull(capsule);
            capsules++;
        }

        @Override
        public void sphere(b3WorldTransform transform, b3Sphere sphere, int color) {
        }

        @Override
        public void hull(b3WorldTransform transform, b3HullData hull, int color) {
            assertNotNull(transform);
            assertNotNull(hull);
            hulls++;
        }

        @Override
        public void triangle(b3WorldTransform transform, b3Triangle triangle, int color) {
        }

        @Override
        public void line(b3Pos from, b3Pos to, int color) {
        }

        @Override
        public void point(b3Pos position, float size, int color) {
        }
    }
}
