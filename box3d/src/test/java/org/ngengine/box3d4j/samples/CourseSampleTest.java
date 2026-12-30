// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashSet;
import java.util.Set;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Triangle;
import org.ngengine.box3d4j.b3WorldTransform;
import org.junit.jupiter.api.Test;

/**
 * Exercises interactive controls and overlays that a headless step alone cannot cover.
 */
final class CourseSampleTest {
    @Test
    void sceneDefaultsFollowTheNativeSolverSettings() {
        try (SampleScene platform = open("Issues / Translation Locked Platform");
                SampleScene linkage = open("Robustness / Bricard Linkage");
                SampleScene motors = open("Robustness / Hinge Joint Motors")) {
            assertEquals(1.0f / 50, platform.timeStep());
            assertEquals(4, platform.subSteps());
            assertEquals(16, linkage.subSteps());
            assertEquals(16, motors.subSteps());
        }
    }

    @Test
    void queryAllGhostPresetsWithBothFilterModes() {
        verifyPresets("Hull", 17);
        verifyPresets("Sphere", 5);
    }

    private static void verifyPresets(String shape, int count) {
        try (SampleScene scene = open("Manifold / " + shape + " Ghost Manifold")) {
            Set<String> seen = new HashSet<>();
            SampleControl preset = control(scene, "preset");
            String first = preset.valueLabel();
            int changed = 0;
            for (int i = 0; i < count; i++) {
                assertTrue(seen.add(preset.valueLabel()), preset.valueLabel());
                Capture filtered = draw(scene);
                control(scene, "filter").activate();
                Capture raw = draw(scene);
                if (raw.lines != filtered.lines || raw.normalHash != filtered.normalHash) {
                    changed++;
                }
                assertTrue(raw.triangles > 0);
                assertEquals(raw.triangles, filtered.triangles);
                assertEquals(1, raw.hulls + raw.spheres);
                control(scene, "filter").activate();
                preset.adjust(1);
            }
            assertEquals(first, preset.valueLabel());
            assertTrue(changed > 0, shape);
        }
    }

    @Test
    void ghostProfilesCanRebuildAsMirroredHeightFields() {
        try (SampleScene scene = open("Ghost / Scenarios")) {
            SampleControl course = control(scene, "course");
            for (int i = 0; i < 9; i++) {
                for (int j = 0; j < 2; j++) {
                    scene.step();
                    assertTrue(Double.isFinite(scene.result().position.y), course.valueLabel());
                    assertTrue(scene.result().shapeCount >= 2, course.valueLabel());
                    control(scene, "mirror").activate();
                    control(scene, "heightField").activate();
                }
                course.adjust(1);
            }
            assertEquals("Flat", course.valueLabel());
        }
    }

    @Test
    void conveyorSpawnsOnScheduleAndRespawnsWithChangedMaterials() {
        try (SampleScene scene = open("Ghost / Conveyor Circuit")) {
            int initial = scene.result().bodyCount;
            step(scene, 14);
            assertEquals(initial, scene.result().bodyCount);
            scene.step();
            assertEquals(initial + 1, scene.result().bodyCount);
            control(scene, "beltSpeed").adjust(-1);
            control(scene, "slideFriction").adjust(1);
            control(scene, "contactRecycling").activate();
            step(scene, 30);
            assertEquals(initial + 3, scene.result().bodyCount);
            assertTrue(draw(scene).lines > 0);
            control(scene, "respawn").activate();
            assertEquals(initial, scene.result().bodyCount);
        }
    }

    @Test
    void moverFindsSupportAndJumpsAfterChangingShape() {
        try (SampleScene scene = open("Character / Dynamic Mover")) {
            step(scene, 10);
            assertTrue(draw(scene).lines > 0);
            assertEquals(1.4f, scene.result().position.y, 0.12f);
            control(scene, "useBox").activate();
            control(scene, "throttle").adjust(4);
            control(scene, "jump").activate();
            control(scene, "shoot").activate();
            int bodies = scene.result().bodyCount;
            step(scene, 3);
            assertTrue(scene.result().position.y > 1.5f);
            assertTrue(scene.result().velocity.z > 0);
            assertEquals(bodies + 1, scene.result().bodyCount);
        }
    }

    @Test
    void waterSamplesCreateIndependentPopulations() {
        try (SampleScene scene = open("Shapes / Buoyancy")) {
            assertEquals(31, scene.result().bodyCount);
            control(scene, "current").adjust(5);
            control(scene, "drop").activate();
            assertEquals(61, scene.result().bodyCount);
            step(scene, 90);
            assertTrue(Double.isFinite(scene.result().position.y));
        }
        try (SampleScene scene = open("Ragdoll / Buoyancy")) {
            int bodies = scene.result().bodyCount;
            assertTrue(bodies > 36);
            control(scene, "reset").activate();
            scene.step();
            assertEquals(bodies, scene.result().bodyCount);
        }
        try (SampleScene scene = open("Benchmark / Buoyancy")) {
            scene.step();
            assertEquals(4001, scene.result().bodyCount);
        }
    }

    private static void step(SampleScene scene, int steps) {
        for (int i = 0; i < steps; i++) {
            scene.step();
        }
    }

    private static SampleScene open(String name) {
        return SampleCatalog.entries()
                .stream()
                .filter((SampleCatalog.Entry entry) -> entry.qualifiedName().equals(name))
                .findFirst()
                .orElseThrow()
                .createScene();
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls()
                .stream()
                .filter((SampleControl control) -> control.id.equals(id))
                .findFirst()
                .orElseThrow();
    }

    private static Capture draw(SampleScene scene) {
        Capture capture = new Capture();
        scene.overlay().draw(capture);
        return capture;
    }

    private static final class Capture implements SampleOverlay.Sink {
        private int capsules;
        private int spheres;
        private int hulls;
        private int triangles;
        private int normalHash;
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
            normalHash = 31 * normalHash + Float.floatToIntBits((float) (to.y - from.y));
        }

        @Override
        public void point(b3Pos position, float size, int color) {
            assertNotNull(position);
        }
    }
}
