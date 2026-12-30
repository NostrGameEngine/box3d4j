package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_DEFAULT_MASK_BITS;
import static org.ngengine.box3d4j.B3.b3DefaultDebugDraw;
import static org.ngengine.box3d4j.B3.b3World_Draw;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3_compoundShape;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicReference;
import org.ngengine.box3d4j.samples.CompoundHulls;
import org.ngengine.box3d4j.samples.CompoundSpheres;
import org.ngengine.box3d4j.samples.MeshTile;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.TileFloor;
import org.ngengine.box3d4j.samples.Village;
import org.ngengine.box3d4j.samples.WorldDebugHooks;
import org.junit.jupiter.api.Test;

final class CompoundSampleBehaviorTest {
    @Test
    void compoundScenesExposeTheUpstreamDebugFixtures() {
        assertCounts(CompoundSpheres.createScene(), 1, 1);
        assertCounts(CompoundHulls.createScene(), 1, 1);
        assertCounts(TileFloor.createScene(), 2, 2);
        assertCounts(MeshTile.createScene(), 1, 1);
        assertCounts(Village.createScene(), 1, 1);
    }

    @Test
    void villageBuildsEveryUpstreamCompoundChildKind() {
        AtomicReference<b3CompoundData> data = new AtomicReference<>();
        WorldDebugHooks hooks = new WorldDebugHooks((b3DebugShape shape, Object context) -> {
            if (shape.type == b3_compoundShape) {
                data.set(shape.compound);
            }
            return new Object();
        }, (Object shape, Object context) -> {
        }, this);
        try (SampleScene scene = Village.createScene(hooks)) {
            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            b3World_Draw(scene.worldId(), draw, B3_DEFAULT_MASK_BITS);
            assertNotNull(data.get());
            assertEquals(8, data.get().capsules.length);
            assertEquals(64, data.get().hulls.length);
            assertEquals(4, data.get().meshes.length);
            assertEquals(8, data.get().spheres.length);
            scene.step();
            assertTrue(Double.isFinite(scene.result().position.x));
            assertEquals(4, scene.controls().size());
            scene.controls().stream().filter(control -> control.id.equals("forward"))
                    .findFirst().orElseThrow().adjust(1);
            scene.controls().stream().filter(control -> control.id.equals("sprint"))
                    .findFirst().orElseThrow().activate();
            scene.step();
            int[] diagnostics = new int[3];
            scene.overlay().draw(new SampleOverlay.Sink() {
                @Override
                public void capsule(b3WorldTransform t, b3Capsule c, int color) {
                }

                @Override
                public void sphere(b3WorldTransform t, b3Sphere s, int color) {
                    diagnostics[0]++;
                }

                @Override
                public void hull(b3WorldTransform t, b3HullData h, int color) {
                }

                @Override
                public void triangle(b3WorldTransform t, b3Triangle v, int color) {
                }

                @Override
                public void line(b3Pos from, b3Pos to, int color) {
                    diagnostics[1]++;
                }

                @Override
                public void point(b3Pos point, float size, int color) {
                    diagnostics[2]++;
                }
            });
            assertTrue(diagnostics[0] >= 1, "overlap and optional cast sphere");
            assertTrue(diagnostics[1] >= 5, "axes plus ray and shape cast lines");
        }
    }

    private static void assertCounts(SampleScene scene, int bodies, int shapes) {
        try (SampleScene closeable = scene) {
            b3Counters counters = b3World_GetCounters(closeable.worldId());
            assertEquals(bodies, counters.bodyCount);
            assertEquals(shapes, counters.shapeCount);
            closeable.step();
            assertTrue(Double.isFinite(closeable.result().position.x));
        }
    }
}
