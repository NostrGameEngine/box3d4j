package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.ngengine.box3d4j.samples.CapsuleCastRay;
import org.ngengine.box3d4j.samples.CastWorld;
import org.ngengine.box3d4j.samples.DistanceDebug;
import org.ngengine.box3d4j.samples.InitialOverlap;
import org.ngengine.box3d4j.samples.LongRayCast;
import org.ngengine.box3d4j.samples.MeshScale;
import org.ngengine.box3d4j.samples.OverlapWorld;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.ShapeCast;
import org.ngengine.box3d4j.samples.ShapeCastDebug;
import org.ngengine.box3d4j.samples.ShapeDistance;
import org.ngengine.box3d4j.samples.TimeOfImpact;
import org.junit.jupiter.api.Test;

final class CollisionSampleBehaviorTest {
    private static final SampleOverlay.Sink DISCARD = new SampleOverlay.Sink() {
        @Override
        public void capsule(b3WorldTransform transform, b3Capsule capsule, int color) {
        }

        @Override
        public void sphere(b3WorldTransform transform, b3Sphere sphere, int color) {
        }

        @Override
        public void hull(b3WorldTransform transform, b3HullData hull, int color) {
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
    };

    @Test
    void collisionScenesExposeThePinnedTopologyAndControls() {
        List<SampleScene> scenes = List.of(
                CastWorld.createScene(), MeshScale.createScene(), ShapeCast.createScene(),
                OverlapWorld.createScene(), LongRayCast.createScene(), InitialOverlap.createScene(),
                ShapeCastDebug.createScene(), DistanceDebug.createScene(), ShapeDistance.createScene(),
                TimeOfImpact.createScene(), CapsuleCastRay.createScene());
        int[][] expected = {
                { 0, 0, 16 }, { 1, 1, 6 }, { 12, 12, 3 }, { 15, 15, 1 }, { 5, 5, 2 }, { 1, 1, 1 },
                { 0, 0, 0 }, { 0, 0, 1 }, { 0, 0, 11 }, { 0, 0, 2 }, { 1, 1, 0 }
        };
        for (int i = 0; i < scenes.size(); ++i) {
            try (SampleScene scene = scenes.get(i)) {
                b3Counters counters = b3World_GetCounters(scene.worldId());
                assertEquals(expected[i][0], counters.bodyCount, scene.name());
                assertEquals(expected[i][1], counters.shapeCount, scene.name());
                assertEquals(expected[i][2], scene.controls().size(), scene.name());
                scene.step();
                assertDoesNotThrow(() -> scene.overlay().draw(DISCARD), scene.name());
            }
        }
    }

    @Test
    void castWorldActionsUseTheUpstreamCircularBodyStore() {
        try (SampleScene scene = CastWorld.createScene()) {
            List<SampleControl> controls = scene.controls();
            controls.get(4).activate();
            assertCounts(scene, 10, 10);
            controls.get(5).activate();
            assertCounts(scene, 20, 20);
            controls.get(6).activate();
            assertCounts(scene, 30, 30);
            controls.get(7).activate();
            controls.get(8).activate();
            assertCounts(scene, 32, 32);
            controls.get(0).adjust(1);
            controls.get(2).adjust(1);
            controls.get(3).activate();
            scene.step();
            scene.overlay().draw(DISCARD);
            controls.get(9).activate();
            assertCounts(scene, 31, 31);
        }
    }

    @Test
    void meshScaleAndInitialOverlapControlsMutateLiveQueries() {
        try (SampleScene scene = MeshScale.createScene()) {
            scene.controls().get(0).adjust(-1);
            scene.controls().get(1).adjust(1);
            scene.controls().get(2).adjust(-1);
            scene.controls().get(5).activate();
            scene.step();
            scene.overlay().draw(DISCARD);
            assertEquals("0.9", scene.controls().get(0).valueLabel());
            assertFalse(scene.controls().get(5).isEnabled());
        }
        try (SampleScene scene = InitialOverlap.createScene()) {
            assertTrue(scene.controls().get(0).isEnabled());
            scene.controls().get(0).activate();
            scene.step();
            scene.overlay().draw(DISCARD);
            assertFalse(scene.controls().get(0).isEnabled());
        }
    }

    private static void assertCounts(SampleScene scene, int bodies, int shapes) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        assertEquals(bodies, counters.bodyCount);
        assertEquals(shapes, counters.shapeCount);
    }
}
