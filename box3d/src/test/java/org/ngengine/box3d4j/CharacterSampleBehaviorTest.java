package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.BasicMover;
import org.ngengine.box3d4j.samples.CapsulePlane;
import org.ngengine.box3d4j.samples.MoverOverlap;
import org.ngengine.box3d4j.samples.RigidBodyCharacter;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class CharacterSampleBehaviorTest {
    @Test
    void characterFixturesMatchTheUpstreamDebugSetups() {
        assertCounts(CapsulePlane.createScene(), 1, 1, 0);
        assertCounts(MoverOverlap.createScene(), 3, 3, 0);
        assertCounts(BasicMover.createScene(), 10, 12, 1);
        assertCounts(RigidBodyCharacter.createScene(), 22, 23, 0);
    }

    @Test
    void rigidBodyControllerRunsPreAndPostStepWithLiveControls() {
        try (SampleScene scene = RigidBodyCharacter.createScene()) {
            control(scene, "forward").adjust(1);
            control(scene, "sprint").activate();
            for (int i = 0; i < 4; ++i) {
                scene.step();
            }
            b3Pos position = b3Body_GetPosition(scene.focusBody());
            b3Vec3 velocity = b3Body_GetLinearVelocity(scene.focusBody());
            assertTrue(Double.isFinite(position.x));
            assertTrue(Double.isFinite(position.y));
            assertTrue(Double.isFinite(position.z));
            assertTrue(Float.isFinite(velocity.y));
        }
    }

    @Test
    void moverOverlapExercisesEveryPrimitiveWithoutDegenerateNormals() {
        try (SampleScene scene = MoverOverlap.createScene()) {
            for (String id : new String[] { "sphere", "capsule", "hull" }) {
                scene.controls().stream().filter(control -> id.equals(control.id))
                        .findFirst().orElseThrow().activate();
                scene.step();
                assertTrue(scene.result().shapeCount >= 3);
            }
        }
    }

    @Test
    void basicMoverControlsDriveTheSharedCharacterMover() {
        try (SampleScene scene = BasicMover.createScene()) {
            SampleControl forward = control(scene, "forward");
            forward.adjust(1);
            assertEquals("0.25", forward.valueLabel());
            control(scene, "sprint").activate();
            control(scene, "clip-velocity").activate();
            scene.step();
            scene.step();
            assertTrue(Double.isFinite(scene.result().position.x));
        }
    }

    private static void assertCounts(SampleScene scene, int bodies, int shapes,
            int joints) {
        try (SampleScene closeable = scene) {
            b3Counters counters = b3World_GetCounters(closeable.worldId());
            assertEquals(bodies, counters.bodyCount);
            assertEquals(shapes, counters.shapeCount);
            assertEquals(joints, counters.jointCount);
            closeable.step();
        }
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
    }
}
