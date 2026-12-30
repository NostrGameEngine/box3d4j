package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.ngengine.box3d4j.samples.CapsuleAndCapsule;
import org.ngengine.box3d4j.samples.CapsuleAndHull;
import org.ngengine.box3d4j.samples.CapsuleAndSphere;
import org.ngengine.box3d4j.samples.HullAndHull;
import org.ngengine.box3d4j.samples.HullAndSphere;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SphereAndSphere;
import org.ngengine.box3d4j.samples.TriangleAndCapsule;
import org.ngengine.box3d4j.samples.TriangleAndHull;
import org.ngengine.box3d4j.samples.TriangleAndSphere;
import org.junit.jupiter.api.Test;

final class ManifoldSampleBehaviorTest {
    @Test
    void manifoldScenesAreQueryOnlyAndDrawEveryUpstreamPrimitivePair() {
        List<SampleScene> scenes = List.of(
                SphereAndSphere.createScene(), CapsuleAndSphere.createScene(),
                HullAndSphere.createScene(), TriangleAndSphere.createScene(),
                CapsuleAndCapsule.createScene(), CapsuleAndHull.createScene(),
                TriangleAndCapsule.createScene(), HullAndHull.createScene(),
                TriangleAndHull.createScene());
        int[][] primitives = {
                { 0, 2, 0, 0 }, { 1, 1, 0, 0 }, { 0, 1, 1, 0 },
                { 0, 1, 0, 1 }, { 2, 0, 0, 0 }, { 1, 0, 1, 0 },
                { 1, 0, 0, 1 }, { 0, 0, 2, 0 }, { 0, 0, 1, 1 }
        };
        for (int i = 0; i < scenes.size(); ++i) {
            try (SampleScene scene = scenes.get(i)) {
                assertEquals(0, b3World_GetCounters(scene.worldId()).bodyCount);
                assertEquals(0, b3World_GetCounters(scene.worldId()).shapeCount);
                assertEquals(9, scene.controls().size());
                CounterSink sink = new CounterSink();
                scene.overlay().draw(sink);
                assertEquals(primitives[i][0], sink.capsules);
                assertEquals(primitives[i][1], sink.spheres);
                assertEquals(primitives[i][2], sink.hulls);
                assertEquals(primitives[i][3], sink.triangles);
                assertTrue(sink.lines >= 3, "world axes must remain visible");
                scene.step();
            }
        }
    }

    @Test
    void cacheFeatureAndTransformControlsRecomputeTheLiveManifold() {
        try (SampleScene scene = HullAndHull.createScene()) {
            SampleControl cache = control(scene, "use-cache");
            assertEquals("OFF", cache.valueLabel());
            cache.activate();
            assertEquals("ON", cache.valueLabel());

            SampleControl feature = control(scene, "feature");
            assertEquals("auto", feature.valueLabel());
            feature.adjust(1);
            assertEquals("faceA", feature.valueLabel());
            feature.adjust(1);
            assertEquals("faceB", feature.valueLabel());
            feature.adjust(1);
            assertEquals("edgePair", feature.valueLabel());

            control(scene, "bx").adjust(1);
            control(scene, "ry").adjust(1);
            assertEquals("0.10", control(scene, "bx").valueLabel());
            assertEquals("5.00", control(scene, "ry").valueLabel());
            control(scene, "reset").activate();
            assertEquals("OFF", cache.valueLabel());
            assertEquals("auto", feature.valueLabel());
            assertEquals("0.00", control(scene, "bx").valueLabel());
            assertEquals("0.00", control(scene, "ry").valueLabel());
        }
    }

    @Test
    void headlessDefaultsExposeTheExpectedContactTopology() {
        assertEquals(0, SphereAndSphere.run(0).pointCount);
        assertEquals(1, CapsuleAndSphere.run(0).pointCount);
        assertEquals(1, HullAndSphere.run(0).pointCount);
        assertEquals(0, TriangleAndSphere.run(0).pointCount);
        assertEquals(1, CapsuleAndCapsule.run(0).pointCount);
        assertEquals(2, CapsuleAndHull.run(0).pointCount);
        assertEquals(2, TriangleAndCapsule.run(0).pointCount);
        assertEquals(4, HullAndHull.run(0).pointCount);
        assertEquals(3, TriangleAndHull.run(0).pointCount);
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
    }

    private static final class CounterSink implements SampleOverlay.Sink {
        int capsules;
        int spheres;
        int hulls;
        int triangles;
        int lines;

        @Override
        public void capsule(b3WorldTransform transform, b3Capsule capsule, int color) {
            assertNotNull(transform);
            assertNotNull(capsule);
            capsules++;
        }

        @Override
        public void sphere(b3WorldTransform transform, b3Sphere sphere, int color) {
            assertNotNull(transform);
            assertNotNull(sphere);
            spheres++;
        }

        @Override
        public void hull(b3WorldTransform transform, b3HullData hull, int color) {
            assertNotNull(transform);
            assertNotNull(hull);
            hulls++;
        }

        @Override
        public void triangle(b3WorldTransform transform, b3Triangle triangle, int color) {
            assertNotNull(transform);
            assertNotNull(triangle);
            triangles++;
        }

        @Override
        public void line(b3Pos from, b3Pos to, int color) {
            assertNotNull(from);
            assertNotNull(to);
            lines++;
        }

        @Override
        public void point(b3Pos position, float size, int color) {
            assertNotNull(position);
        }
    }
}
