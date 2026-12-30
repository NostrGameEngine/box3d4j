package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.ngengine.box3d4j.samples.BigBoxMesh;
import org.ngengine.box3d4j.samples.BoxMesh;
import org.ngengine.box3d4j.samples.Cylinder;
import org.ngengine.box3d4j.samples.HollowBox;
import org.ngengine.box3d4j.samples.MeshCreationBenchmark;
import org.ngengine.box3d4j.samples.MeshReflection;
import org.ngengine.box3d4j.samples.MeshViewer;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.VoxelMesh;
import org.junit.jupiter.api.Test;

final class MeshSampleBehaviorTest {
    @Test
    void meshScenesExposeTheExactUpstreamWorldSizesAndControls() {
        List<SampleScene> scenes = List.of(BigBoxMesh.createScene(), BoxMesh.createScene(),
                MeshReflection.createScene(), MeshViewer.createScene(),
                MeshCreationBenchmark.createScene(), VoxelMesh.createScene(),
                HollowBox.createScene());
        int[][] expected = { { 2, 2, 0, 3 }, { 3, 3, 0, 3 }, { 246, 286, 280, 3 },
                { 1, 1, 0, 6 }, { 0, 0, 0, 0 }, { 2, 2, 0, 0 }, { 15, 15, 0, 0 } };
        try {
            for (int i = 0; i < scenes.size(); ++i) {
                try (SampleScene scene = scenes.get(i)) {
                    b3Counters counters = b3World_GetCounters(scene.worldId());
                    assertEquals(expected[i][0], counters.bodyCount, scene.name());
                    assertEquals(expected[i][1], counters.shapeCount, scene.name());
                    assertEquals(expected[i][2], counters.jointCount, scene.name());
                    assertEquals(expected[i][3], scene.controls().size(), scene.name());
                    scene.step();
                }
            }
        } finally {
            scenes.forEach(SampleScene::close);
        }
    }

    @Test
    void boxAndReflectionControlsRebuildBodiesAndReflectedMeshes() {
        try (SampleScene scene = BigBoxMesh.createScene()) {
            assertEquals("Cylinder", control(scene, "shape").valueLabel());
            control(scene, "shape").adjust(-2);
            assertEquals("Capsule", control(scene, "shape").valueLabel());
            control(scene, "scale-x").adjust(-20);
            assertEquals("-1.0", control(scene, "scale-x").valueLabel());
            assertTrue(b3Body_IsValid(scene.focusBody()));
            assertEquals(2, b3World_GetCounters(scene.worldId()).bodyCount);
        }
        try (SampleScene scene = MeshReflection.createScene()) {
            assertEquals("Negative", control(scene, "sign-x").valueLabel());
            assertEquals("Positive", control(scene, "sign-y").valueLabel());
            control(scene, "sign-x").adjust(1);
            control(scene, "sign-y").adjust(-1);
            assertEquals("Positive", control(scene, "sign-x").valueLabel());
            assertEquals("Negative", control(scene, "sign-y").valueLabel());
            assertEquals(286, b3World_GetCounters(scene.worldId()).shapeCount);
        }
    }

    @Test
    void viewerRebuildsItsBvhAndDrawsTheSelectedLevel() {
        try (SampleScene scene = MeshViewer.createScene()) {
            assertEquals("voxel 01", control(scene, "index").valueLabel());
            assertEquals("median split", control(scene, "split").valueLabel());
            assertEquals("ON", control(scene, "concave-edges").valueLabel());
            assertEquals("ON", control(scene, "weld-vertices").valueLabel());
            control(scene, "index").adjust(1);
            control(scene, "split").adjust(1);
            control(scene, "concave-edges").activate();
            control(scene, "weld-vertices").activate();
            assertEquals("voxel 02", control(scene, "index").valueLabel());
            assertEquals("sah binning", control(scene, "split").valueLabel());
            assertEquals("OFF", control(scene, "concave-edges").valueLabel());
            assertEquals("OFF", control(scene, "weld-vertices").valueLabel());
            control(scene, "draw-level").adjust(1);
            CounterSink sink = new CounterSink();
            scene.overlay().draw(sink);
            assertTrue(sink.lines >= 15, "axes plus root BVH bounds");
        }
    }

    @Test
    void creationBenchmarkBuildsAllFourPinnedMeshes() {
        MeshCreationBenchmark.Result result = MeshCreationBenchmark.run(1);
        assertEquals(4, result.meshCount);
        assertEquals(11516, result.triangleCount);
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
    }

    private static final class CounterSink implements SampleOverlay.Sink {
        int lines;

        @Override
        public void capsule(b3WorldTransform t, b3Capsule c, int color) {
        }

        @Override
        public void sphere(b3WorldTransform t, b3Sphere s, int color) {
        }

        @Override
        public void hull(b3WorldTransform t, b3HullData h, int color) {
        }

        @Override
        public void triangle(b3WorldTransform t, b3Triangle v, int color) {
        }

        @Override
        public void line(b3Pos from, b3Pos to, int color) {
            lines++;
        }

        @Override
        public void point(b3Pos position, float size, int color) {
        }
    }
}
