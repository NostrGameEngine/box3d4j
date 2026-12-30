package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_GRAPH_COLOR_COUNT;
import static org.ngengine.box3d4j.B3.b3Body_GetJoints;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetType;
import static org.ngengine.box3d4j.B3.b3Body_IsBullet;
import static org.ngengine.box3d4j.B3.b3Body_IsEnabled;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Joint_GetType;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3_distanceJoint;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_motorJoint;
import static org.ngengine.box3d4j.B3.b3_parallelJoint;
import static org.ngengine.box3d4j.B3.b3_prismaticJoint;
import static org.ngengine.box3d4j.B3.b3_revoluteJoint;
import static org.ngengine.box3d4j.B3.b3_sphericalJoint;
import static org.ngengine.box3d4j.B3.b3_weldJoint;
import static org.ngengine.box3d4j.B3.b3_wheelJoint;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.ngengine.box3d4j.samples.BallAndChain;
import org.ngengine.box3d4j.samples.BodyCast;
import org.ngengine.box3d4j.samples.BodyType;
import org.ngengine.box3d4j.samples.Bridge;
import org.ngengine.box3d4j.samples.DisableBody;
import org.ngengine.box3d4j.samples.Door;
import org.ngengine.box3d4j.samples.Driving;
import org.ngengine.box3d4j.samples.GearLift;
import org.ngengine.box3d4j.samples.JengaStack;
import org.ngengine.box3d4j.samples.MotionLocksSample;
import org.ngengine.box3d4j.samples.MotorJointSample;
import org.ngengine.box3d4j.samples.OverflowColorPile;
import org.ngengine.box3d4j.samples.OverlapRecovery;
import org.ngengine.box3d4j.samples.ParallelJointSample;
import org.ngengine.box3d4j.samples.PrismaticJointSample;
import org.ngengine.box3d4j.samples.RevoluteJointSample;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SensorHits;
import org.ngengine.box3d4j.samples.SphericalJointSample;
import org.ngengine.box3d4j.samples.StaticInvoke;
import org.ngengine.box3d4j.samples.TopDownFriction;
import org.ngengine.box3d4j.samples.Weeble;
import org.ngengine.box3d4j.samples.WeldJointSample;
import org.ngengine.box3d4j.samples.WheelJointSample;
import org.ngengine.box3d4j.samples.Wind;
import org.junit.jupiter.api.Test;

final class SampleControlTest {
    @Test
    void bodyTypeChoiceAppliesTheUpstreamKinematicTransition() {
        try (SampleScene scene = BodyType.createScene()) {
            SampleControl type = scene.controls().get(0);
            assertEquals("Dynamic", type.valueLabel());
            type.adjust(-1);
            assertEquals("Kinematic", type.valueLabel());
            assertEquals(b3_kinematicBody, b3Body_GetType(scene.focusBody()));
            assertEquals(-3.0f, b3Body_GetLinearVelocity(scene.focusBody()).x);

            SampleControl enable = scene.controls().get(1);
            assertTrue(enable.isEnabled());
            enable.activate();
            assertFalse(enable.isEnabled());
        }
    }

    @Test
    void weebleActionsAndMagnitudeMutateTheLiveWorld() {
        try (SampleScene scene = Weeble.createScene()) {
            SampleControl teleport = scene.controls().get(0);
            SampleControl explode = scene.controls().get(1);
            SampleControl magnitude = scene.controls().get(2);
            teleport.activate();
            assertEquals(5.0f, b3Body_GetPosition(scene.focusBody()).y);
            magnitude.adjust(1);
            assertEquals("25000", magnitude.valueLabel());
            explode.activate();
            assertTrue(b3LengthSquared(b3Body_GetLinearVelocity(scene.focusBody())) > 0.0f);
        }
    }

    @Test
    void disableToggleControlsTheSameLinkDrivenByTheStepHook() {
        try (SampleScene scene = DisableBody.createScene()) {
            SampleControl link = scene.controls().get(0);
            assertTrue(b3Body_IsEnabled(scene.focusBody()));
            link.activate();
            assertFalse(b3Body_IsEnabled(scene.focusBody()));
            scene.step();
            link.activate();
            assertTrue(b3Body_IsEnabled(scene.focusBody()));
        }
    }

    @Test
    void jointSamplesExposeLiveUpstreamControls() {
        try (SampleScene scene = MotorJointSample.createScene()) {
            assertJoint(scene, b3_motorJoint, 4);
            scene.controls().get(0).adjust(1);
            scene.controls().get(3).activate();
            scene.step();
        }
        try (SampleScene scene = PrismaticJointSample.createScene()) {
            assertJoint(scene, b3_prismaticJoint, 10);
            scene.controls().get(3).activate();
            scene.controls().get(5).adjust(1);
            scene.step();
        }
        try (SampleScene scene = SphericalJointSample.createScene()) {
            assertJoint(scene, b3_sphericalJoint, 16);
            scene.controls().get(5).activate();
            scene.controls().get(7).adjust(1);
            scene.step();
        }
        try (SampleScene scene = ParallelJointSample.createScene()) {
            assertJoint(scene, b3_parallelJoint, 2);
            scene.controls().get(0).adjust(-1);
            scene.step();
        }
        try (SampleScene scene = RevoluteJointSample.createScene()) {
            assertJoint(scene, b3_revoluteJoint, 10);
            scene.controls().get(3).activate();
            scene.controls().get(5).adjust(1);
            scene.step();
        }
        try (SampleScene scene = WeldJointSample.createScene()) {
            assertJoint(scene, b3_weldJoint, 4);
            scene.controls().get(0).adjust(1);
            scene.step();
        }
        try (SampleScene scene = WheelJointSample.createScene()) {
            assertJoint(scene, b3_wheelJoint, 16);
            scene.controls().get(3).activate();
            scene.controls().get(5).adjust(1);
            scene.step();
        }
        try (SampleScene scene = BallAndChain.createScene()) {
            assertJoint(scene, b3_sphericalJoint, 0);
            assertEquals(33, b3World_GetCounters(scene.worldId()).jointCount);
            scene.step();
        }
        try (SampleScene scene = TopDownFriction.createScene()) {
            assertJoint(scene, b3_motorJoint, 1);
            assertEquals(100, b3World_GetCounters(scene.worldId()).jointCount);
            scene.controls().get(0).activate();
            scene.step();
        }
        try (SampleScene scene = Door.createScene()) {
            assertJoint(scene, b3_revoluteJoint, 6);
            assertEquals(2, b3World_GetCounters(scene.worldId()).jointCount);
            scene.controls().get(0).activate();
            scene.controls().get(2).activate();
            scene.step();
        }
        try (SampleScene scene = Bridge.createScene()) {
            assertJoint(scene, b3_sphericalJoint, 1);
            assertEquals(302, b3World_GetCounters(scene.worldId()).jointCount);
            scene.controls().get(0).adjust(-1);
            scene.step();
        }
        try (SampleScene scene = MotionLocksSample.createScene()) {
            assertJoint(scene, b3_distanceJoint, 5);
            assertEquals(4, b3World_GetCounters(scene.worldId()).jointCount);
            scene.controls().get(0).activate();
            scene.controls().get(4).activate();
            scene.step();
        }
        try (SampleScene scene = Driving.createScene()) {
            assertJoint(scene, b3_parallelJoint, 13);
            assertEquals(5, b3World_GetCounters(scene.worldId()).jointCount);
            scene.controls().get(11).adjust(1);
            scene.controls().get(12).adjust(-1);
            scene.step();
            assertTrue(b3LengthSquared(b3Body_GetLinearVelocity(scene.focusBody())) > 0.0f);
        }
        try (SampleScene scene = GearLift.createScene()) {
            assertJoint(scene, b3_revoluteJoint, 3);
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertEquals(205, counters.bodyCount);
            assertEquals(274, counters.shapeCount);
            assertEquals(85, counters.jointCount);
            scene.controls().get(0).activate();
            scene.controls().get(2).adjust(1);
            scene.step();
            assertTrue(Double.isFinite(b3Body_GetPosition(scene.focusBody()).y));
        }
    }

    @Test
    void staticInvokeControlsAndDelayedCreationFollowTheUpstreamStep() {
        try (SampleScene scene = StaticInvoke.createScene()) {
            assertEquals(2, scene.controls().size());
            assertEquals(2, b3World_GetCounters(scene.worldId()).bodyCount);
            scene.controls().get(0).activate();
            assertTrue(scene.controls().get(0).isEnabled());
            for (int i = 0; i < 20; ++i) {
                scene.step();
            }
            assertEquals(3, b3World_GetCounters(scene.worldId()).bodyCount);
            scene.controls().get(1).activate();
            assertEquals(2, b3World_GetCounters(scene.worldId()).bodyCount);
            scene.controls().get(1).activate();
            assertEquals(3, b3World_GetCounters(scene.worldId()).bodyCount);
        }
    }

    @Test
    void windControlsRebuildTheLiveChainAndPreserveAValidFocusBody() {
        try (SampleScene scene = Wind.createScene()) {
            assertEquals(5, scene.controls().size());
            assertEquals(12, b3World_GetCounters(scene.worldId()).bodyCount);
            scene.controls().get(0).adjust(-1);
            assertEquals("Capsule", scene.controls().get(0).valueLabel());
            assertTrue(b3Body_IsValid(scene.focusBody()));
            for (int i = 0; i < 5; ++i) {
                scene.controls().get(4).adjust(-1);
            }
            assertEquals("5", scene.controls().get(4).valueLabel());
            assertEquals(7, b3World_GetCounters(scene.worldId()).bodyCount);
            assertTrue(b3Body_IsValid(scene.focusBody()));
            scene.controls().get(1).adjust(1);
            scene.step();
            scene.step();
            assertTrue(b3LengthSquared(b3Body_GetLinearVelocity(scene.focusBody())) > 0.0f);
        }
    }

    @Test
    void bodyCastRunsQueriesWithoutAdvancingItsKinematicBody() {
        try (SampleScene scene = BodyCast.createScene()) {
            b3Quat rotation = b3Body_GetRotation(scene.focusBody());
            BodyCast.QueryResult result = BodyCast.query(scene.focusBody());
            assertTrue(result.overlaps);
            assertEquals(1, result.planeCount);
            scene.controls().get(0).adjust(1);
            scene.step();
            scene.step();
            b3Quat after = b3Body_GetRotation(scene.focusBody());
            assertEquals(rotation.v.x, after.v.x);
            assertEquals(rotation.v.y, after.v.y);
            assertEquals(rotation.v.z, after.v.z);
            assertEquals(rotation.s, after.s);
        }
    }

    @Test
    void jengaShapeChoiceRebuildsTheStackAndPreservesFocus() {
        try (SampleScene scene = JengaStack.createScene()) {
            assertEquals(1, scene.controls().size());
            assertEquals("Hull", scene.controls().get(0).valueLabel());
            assertEquals(81, b3World_GetCounters(scene.worldId()).bodyCount);
            scene.controls().get(0).adjust(-1);
            assertEquals("Capsule", scene.controls().get(0).valueLabel());
            assertEquals(81, b3World_GetCounters(scene.worldId()).bodyCount);
            assertEquals(81, b3World_GetCounters(scene.worldId()).shapeCount);
            assertTrue(b3Body_IsValid(scene.focusBody()));
            scene.step();
            assertTrue(Double.isFinite(b3Body_GetPosition(scene.focusBody()).y));
        }
    }

    @Test
    void overlapRecoveryControlsRebuildBodiesAndRetuneTheWorld() {
        try (SampleScene scene = OverlapRecovery.createScene()) {
            assertEquals(7, scene.controls().size());
            assertEquals(11, b3World_GetCounters(scene.worldId()).bodyCount);
            scene.controls().get(1).adjust(1);
            assertEquals("5", scene.controls().get(1).valueLabel());
            assertEquals(16, b3World_GetCounters(scene.worldId()).bodyCount);
            scene.controls().get(0).adjust(1);
            scene.controls().get(2).adjust(1);
            scene.controls().get(3).adjust(1);
            scene.controls().get(4).adjust(1);
            scene.controls().get(5).adjust(-1);
            scene.controls().get(6).activate();
            assertTrue(b3Body_IsValid(scene.focusBody()));
            scene.step();
            assertTrue(Double.isFinite(b3Body_GetPosition(scene.focusBody()).y));
        }
    }

    /**
     * Direct behavioral port of upstream WorldTest / TestOverflowColorPile.
     */
    @Test
    void overflowColorPileExercisesTheOverflowSolverColor() {
        try (SampleScene scene = OverflowColorPile.createScene()) {
            assertEquals(27, b3World_GetCounters(scene.worldId()).bodyCount);
            for (int i = 0; i < 10; ++i) {
                scene.step();
            }
            b3Counters counters = b3World_GetCounters(scene.worldId());
            assertTrue(counters.contactCount > 0);
            assertTrue(counters.colorCounts[B3_GRAPH_COLOR_COUNT - 1] > 0);
            assertTrue(Double.isFinite(b3Body_GetPosition(scene.focusBody()).y));
        }
    }

    @Test
    void sensorHitsControlsRelaunchTheVisitorWithTheSelectedBulletMode() {
        try (SampleScene scene = SensorHits.createScene()) {
            assertEquals(2, scene.controls().size());
            assertTrue(scene.controls().get(0).isEnabled());
            assertTrue(b3Body_IsBullet(scene.focusBody()));
            int generation = scene.focusBody().generation;
            scene.controls().get(0).activate();
            scene.controls().get(1).activate();
            assertFalse(scene.controls().get(0).isEnabled());
            assertFalse(b3Body_IsBullet(scene.focusBody()));
            assertTrue(scene.focusBody().generation != generation);
            scene.step();
            assertTrue(Double.isFinite(b3Body_GetPosition(scene.focusBody()).x));
        }
    }

    private static void assertJoint(SampleScene scene, int expectedType, int controlCount) {
        assertEquals(controlCount, scene.controls().size());
        b3JointId[] joints = new b3JointId[16];
        int count = b3Body_GetJoints(scene.focusBody(), joints, joints.length);
        assertTrue(count > 0);
        boolean found = false;
        for (int i = 0; i < count; ++i) {
            found |= b3Joint_GetType(joints[i]) == expectedType;
        }
        assertTrue(found, "expected joint type " + expectedType);
    }
}
