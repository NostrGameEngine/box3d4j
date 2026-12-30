package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.BodyCast;
import org.ngengine.box3d4j.samples.CompoundHulls;
import org.ngengine.box3d4j.samples.CompoundSpheres;
import org.ngengine.box3d4j.samples.ConveyorMesh;
import org.ngengine.box3d4j.samples.Door;
import org.ngengine.box3d4j.samples.Driving;
import org.ngengine.box3d4j.samples.HeightField;
import org.ngengine.box3d4j.samples.Kinematic;
import org.ngengine.box3d4j.samples.MeshTile;
import org.ngengine.box3d4j.samples.MotorJointSample;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SimpleCompound;
import org.ngengine.box3d4j.samples.TileFloor;
import org.ngengine.box3d4j.samples.Weeble;
import org.junit.jupiter.api.Test;

final class DiagnosticOverlayBehaviorTest {
    @Test
    void weebleDoorAndKinematicExposeTheirPinnedWorldDiagnostics() {
        try (SampleScene scene = Weeble.createScene()) {
            OverlayCount count = draw(scene);
            assertEquals(1, count.spheres);
            assertEquals(2, count.lines);
        }

        try (SampleScene scene = Door.createScene()) {
            assertEquals(1, draw(scene).points);
        }

        try (SampleScene scene = Kinematic.createScene()) {
            for (int i = 0; i < 122; ++i) {
                scene.step();
            }
            OverlayCount count = draw(scene);
            assertEquals(1, count.lines);
            assertEquals(1, count.points);
        }
    }

    @Test
    void bodyCastDrawsEveryPinnedQueryDiagnostic() {
        try (SampleScene scene = BodyCast.createScene()) {
            scene.step();
            BodyCast.QueryResult result = BodyCast.query(scene.focusBody());
            OverlayCount count = draw(scene);
            assertEquals(1, count.hulls);
            assertEquals(1, count.spheres);
            assertEquals(2, count.capsules);
            assertEquals(5 + (result.ray.hit ? 1 : 0) + (result.shape.hit ? 1 : 0)
                    + result.planeCount, count.lines);
            assertEquals(4 + (result.ray.hit ? 1 : 0), count.points);
        }
    }

    @Test
    void compoundAndJointSamplesExposeTheirPinnedReferenceAxes() {
        assertAxes(SimpleCompound.createScene());
        assertAxes(CompoundSpheres.createScene());
        assertAxes(CompoundHulls.createScene());
        assertAxes(TileFloor.createScene());
        assertAxes(MeshTile.createScene());
        assertAxes(MotorJointSample.createScene());
        assertAxes(Driving.createScene());
    }

    @Test
    void heightFieldControlsRebuildAndBothCastModesRemainVisible() {
        try (SampleScene scene = HeightField.createScene()) {
            assertEquals(9, scene.controls().size());
            OverlayCount sphereCast = draw(scene);
            assertEquals(1, sphereCast.spheres);
            assertEquals(1, b3World_GetCounters(scene.worldId()).bodyCount);

            scene.controls().get(8).adjust(-1);
            scene.controls().get(8).adjust(-1);
            scene.step();
            OverlayCount rayCast = draw(scene);
            assertEquals(0, rayCast.spheres);
            org.junit.jupiter.api.Assertions.assertTrue(rayCast.lines >= 4);
            org.junit.jupiter.api.Assertions.assertTrue(rayCast.points >= 2);
            assertEquals("0.0", scene.controls().get(8).valueLabel());
            assertEquals(1, b3World_GetCounters(scene.worldId()).bodyCount);

            scene.controls().get(3).activate();
            scene.controls().get(0).adjust(1);
            scene.controls().get(1).adjust(1);
            assertEquals(1, b3World_GetCounters(scene.worldId()).bodyCount);
            assertEquals(1, b3World_GetCounters(scene.worldId()).shapeCount);
        }
    }

    @Test
    void conveyorMeshLabelsUpwardTrianglesAndTheirTangentVelocities() {
        try (SampleScene scene = ConveyorMesh.createScene()) {
            OverlayCount count = draw(scene);
            assertTrue(count.labels > 0);
            assertEquals(count.labels + 3, count.lines);
        }
    }

    private static void assertAxes(SampleScene scene) {
        try (SampleScene owned = scene) {
            assertEquals(3, draw(owned).lines, owned.name());
        }
    }

    private static OverlayCount draw(SampleScene scene) {
        OverlayCount count = new OverlayCount();
        scene.overlay().draw(count);
        return count;
    }

    private static final class OverlayCount implements SampleOverlay.Sink {
        int spheres;
        int capsules;
        int hulls;
        int lines;
        int points;
        int labels;

        @Override
        public void capsule(b3WorldTransform transform, b3Capsule capsule, int color) {
            capsules++;
        }

        @Override
        public void sphere(b3WorldTransform transform, b3Sphere sphere, int color) {
            spheres++;
        }

        @Override
        public void hull(b3WorldTransform transform, b3HullData hull, int color) {
            hulls++;
        }

        @Override
        public void triangle(b3WorldTransform transform, b3Triangle triangle, int color) {
        }

        @Override
        public void line(b3Pos from, b3Pos to, int color) {
            lines++;
        }

        @Override
        public void point(b3Pos position, float size, int color) {
            points++;
        }

        @Override
        public void text(b3Pos position, String text, int color) {
            labels++;
        }
    }
}
