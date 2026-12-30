package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3World_SetCustomFilterCallback;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.BenchmarkChains;
import org.ngengine.box3d4j.samples.BenchmarkDestruction;
import org.ngengine.box3d4j.samples.BenchmarkJunkyard;
import org.ngengine.box3d4j.samples.BenchmarkLargeWorld;
import org.ngengine.box3d4j.samples.BenchmarkSensor;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class BenchmarkCompletionSampleBehaviorTest {
    @Test
    void sensorRetainsThePinnedReleaseGridAndThirtySecondStepSpawn() {
        try (SampleScene scene = BenchmarkSensor.createScene()) {
            assertTopology(scene, 1681, 1681, 0);
            for (int i = 0; i < 32; ++i) {
                scene.step();
            }
            assertTopology(scene, 1721, 1721, 0);
            assertTrue(b3Body_IsValid(scene.focusBody()));
        }
    }

    @Test
    void customFilteringIsAppliedToSensorOverlapGeneration() {
        assertEquals(0, overlapWithFilter(false));
        assertEquals(1, overlapWithFilter(true));
    }

    @Test
    void chainsRetainsTheTwentyFiveSquaredFourLinkFixture() {
        try (SampleScene scene = BenchmarkChains.createScene()) {
            assertTopology(scene, 2501, 2501, 1875);
            scene.step();
            assertTrue(Double.isFinite(scene.result().position.x));
        }
    }

    @Test
    void destructionUsesThePinnedXorShiftReleaseSpawn() {
        try (SampleScene scene = BenchmarkDestruction.createScene()) {
            assertTopology(scene, 4027, 4027, 0);
            int[] spheres = { 0 };
            scene.overlay().draw(new EmptySink() {
                @Override
                public void sphere(b3WorldTransform t, b3Sphere s, int c) {
                    ++spheres[0];
                }
            });
            assertEquals(2, spheres[0]);
        }
    }

    @Test
    void junkyardRetainsTheTwentyFourRockLayersAndPusher() {
        try (SampleScene scene = BenchmarkJunkyard.createScene()) {
            assertTopology(scene, 10586, 10590, 0);
            b3Pos before = b3Body_GetPosition(scene.focusBody());
            scene.step();
            b3Pos after = b3Body_GetPosition(scene.focusBody());
            assertTrue(b3Length(b3SubPos(before, after)) > 0.0f);
        }
    }

    @Test
    void largeWorldUsesTheReleaseMillionBodyConstants() {
        assertEquals(1000, BenchmarkLargeWorld.GRID_COUNT);
        assertEquals(1_000_000,
                BenchmarkLargeWorld.GRID_COUNT * BenchmarkLargeWorld.GRID_COUNT);
        assertEquals(100, BenchmarkLargeWorld.SPHERE_COUNT);
        assertEquals(5, BenchmarkLargeWorld.DROP_INTERVAL);
        assertEquals(10.0f, BenchmarkLargeWorld.CELL_SIZE);
    }

    private static int overlapWithFilter(boolean accept) {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3World_SetCustomFilterCallback(world,
                    (b3ShapeId a, b3ShapeId b, Object context) -> (Boolean) context,
                    accept);
            b3BodyId sensorBody = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef sensorDef = b3DefaultShapeDef();
            sensorDef.isSensor = true;
            sensorDef.enableSensorEvents = true;
            sensorDef.enableCustomFiltering = true;
            b3CreateHullShape(sensorBody, sensorDef, b3MakeCubeHull(1.0f).base);

            b3BodyDef visitorDef = b3DefaultBodyDef();
            visitorDef.type = b3_dynamicBody;
            b3BodyId visitor = b3CreateBody(world, visitorDef);
            b3ShapeDef visitorShapeDef = b3DefaultShapeDef();
            visitorShapeDef.enableSensorEvents = true;
            b3CreateSphereShape(visitor, visitorShapeDef,
                    new b3Sphere(b3Vec3_zero, 0.5f));
            b3World_Step(world, 1.0f / 60.0f, 4);
            return b3World_GetSensorEvents(world).beginCount;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void assertTopology(SampleScene scene, int bodies, int shapes, int joints) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        assertEquals(bodies, counters.bodyCount, scene.name());
        assertEquals(shapes, counters.shapeCount, scene.name());
        assertEquals(joints, counters.jointCount, scene.name());
    }

    private static class EmptySink implements SampleOverlay.Sink {
        @Override
        public void capsule(b3WorldTransform t, b3Capsule s, int c) {
        }

        @Override
        public void sphere(b3WorldTransform t, b3Sphere s, int c) {
        }

        @Override
        public void hull(b3WorldTransform t, b3HullData h, int c) {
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
    }
}
