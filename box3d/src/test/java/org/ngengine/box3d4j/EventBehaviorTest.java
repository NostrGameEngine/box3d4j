package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetJointEvents;
import static org.ngengine.box3d4j.B3.b3World_SetHitEventThreshold;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.HitEvent;
import org.ngengine.box3d4j.samples.JointEvent;
import org.ngengine.box3d4j.samples.MoveEvent;
import org.ngengine.box3d4j.samples.PersistentContact;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SensorHits;
import org.ngengine.box3d4j.samples.SensorVisit;
import org.junit.jupiter.api.Test;

final class EventBehaviorTest {
    @Test
    void sensorVisitDestroysTheVisitorOnBeginTouch() {
        try (SampleScene scene = SensorVisit.createScene()) {
            b3BodyId visitor = scene.focusBody();
            assertTrue(b3Body_IsValid(visitor));
            for (int i = 0; i < 120 && b3Body_IsValid(visitor); ++i) {
                scene.step();
            }
            assertFalse(b3Body_IsValid(visitor));
            assertEquals(1, b3World_GetCounters(scene.worldId()).bodyCount);
        }
    }

    @Test
    void movePersistentAndJointSamplesConsumeTheirEventStreams() {
        try (SampleScene scene = MoveEvent.createScene()) {
            scene.step();
            assertTrue(b3World_GetBodyEvents(scene.worldId()).moveCount > 0);
        }
        try (SampleScene scene = PersistentContact.createScene()) {
            for (int i = 0; i < 120 && b3World_GetCounters(scene.worldId()).contactCount == 0; ++i) {
                scene.step();
            }
            assertTrue(b3World_GetCounters(scene.worldId()).contactCount > 0);
        }
        try (SampleScene scene = JointEvent.createScene()) {
            assertEquals(4, b3World_GetCounters(scene.worldId()).jointCount);
            scene.step();
            assertTrue(b3World_GetJointEvents(scene.worldId()).count >= 0);
        }
    }

    @Test
    void hitAndPersistentContactExposeThePinnedDiagnosticOverlays() {
        try (SampleScene scene = HitEvent.createScene()) {
            b3World_SetHitEventThreshold(scene.worldId(), 0.0f);
            OverlayCount count = new OverlayCount();
            for (int i = 0; i < 240 && count.points == 0; ++i) {
                scene.step();
                count = draw(scene);
            }
            assertTrue(count.points > 0);
            assertEquals(count.points + 3, count.lines);
            assertEquals(count.points, count.labels);
        }

        try (SampleScene scene = PersistentContact.createScene()) {
            OverlayCount count = new OverlayCount();
            for (int i = 0; i < 240 && count.points == 0; ++i) {
                scene.step();
                count = draw(scene);
            }
            assertTrue(count.points > 0);
            assertEquals(count.points, count.lines);
            assertEquals(count.points, count.labels);
        }

        try (SampleScene scene = SensorHits.createScene()) {
            OverlayCount count = new OverlayCount();
            for (int i = 0; i < 60 && count.lines == 0; ++i) {
                scene.step();
                count = draw(scene);
            }
            assertTrue(count.lines > 0);
            assertEquals(0, count.lines % 3);
        }
    }

    private static OverlayCount draw(SampleScene scene) {
        OverlayCount count = new OverlayCount();
        scene.overlay().draw(count);
        return count;
    }

    private static final class OverlayCount implements SampleOverlay.Sink {
        int lines;
        int points;
        int labels;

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
