package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetJointCount;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetMotionLocks;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.box3d4j.B3.b3Body_IsAwake;
import static org.box3d4j.B3.b3Body_IsFixedRotation;
import static org.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3Body_SetFixedRotation;
import static org.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.box3d4j.B3.b3ClosestPointOnTriangle;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateMotionLockJoint;
import static org.box3d4j.B3.b3CreateMotorJoint;
import static org.box3d4j.B3.b3CreateMoverJoint;
import static org.box3d4j.B3.b3CreatePogoJoint;
import static org.box3d4j.B3.b3CreatePrismaticJoint;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateSphericalJoint;
import static org.box3d4j.B3.b3CreateTireJoint;
import static org.box3d4j.B3.b3CreateWheelJoint;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultMotionLockJointDef;
import static org.box3d4j.B3.b3DefaultMotorJointDef;
import static org.box3d4j.B3.b3DefaultMoverJointDef;
import static org.box3d4j.B3.b3DefaultPogoJointDef;
import static org.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.box3d4j.B3.b3DefaultTireJointDef;
import static org.box3d4j.B3.b3DefaultWheelJointDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyJoint;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3GetTaskTypeName;
import static org.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.box3d4j.B3.b3Joint_GetLocalFrameA;
import static org.box3d4j.B3.b3Joint_SetLocalFrameA;
import static org.box3d4j.B3.b3LengthSquared;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3MotionLockJoint_EnableLinearLock;
import static org.box3d4j.B3.b3MotionLockJoint_IsAngularLockEnabled;
import static org.box3d4j.B3.b3MotionLockJoint_IsLinearLockEnabled;
import static org.box3d4j.B3.b3MotorJoint_SetMaxVelocityForce;
import static org.box3d4j.B3.b3MotorJoint_SetMaxVelocityTorque;
import static org.box3d4j.B3.b3MoverJoint_GetLinearVelocity;
import static org.box3d4j.B3.b3MoverJoint_SetMaxVelocityForce;
import static org.box3d4j.B3.b3PogoJoint_GetImpulse;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.box3d4j.B3.b3Shape_ApplyWind;
import static org.box3d4j.B3.b3TireJoint_GetNormal;
import static org.box3d4j.B3.b3TireJoint_GetSuspensionLength;
import static org.box3d4j.B3.b3TireJoint_SetBrakeForce;
import static org.box3d4j.B3.b3TireJoint_SetContact;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3Vec3_axisX;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3World_OverlapAABB_Static;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_featureVertex2;
import static org.box3d4j.B3.b3_taskTypeCount;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;

final class UpstreamExtensionsTest {
    private static final float STEP = 1.0f / 60;

    @Test
    void staticQueriesDoNotWaitForStepMonitorOrVisitMovingShapes() throws Exception {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        ExecutorService worker = Executors.newSingleThreadExecutor();
        try {
            b3ShapeDef shape = b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3BodyDef def = b3DefaultBodyDef();
            b3CreateSphereShape(b3CreateBody(world, def), shape, sphere);
            def.type = b3_dynamicBody;
            b3CreateSphereShape(b3CreateBody(world, def), shape, sphere);
            b3AABB bounds = new b3AABB(new b3Vec3(-3, -3, -3), new b3Vec3(3, 3, 3));
            b3QueryFilter filter = b3DefaultQueryFilter();
            synchronized (B3WorldPort.class) {
                Future<b3TreeStats> task = worker.submit(() -> b3World_OverlapAABB_Static(world, bounds,
                        filter, (b3ShapeId id, Object context) -> {
                            assertEquals(1, id.index1);
                            return true;
                        }, null));
                assertEquals(1, task.get(5, TimeUnit.SECONDS).leafVisits);
            }
            filter.maskBits = 0;
            b3World_OverlapAABB_Static(world, bounds, filter,
                    (b3ShapeId id, Object context) -> fail("Filtered shape reached callback"), null);
        } finally {
            worker.shutdownNow();
            b3DestroyWorld(world);
        }
    }

    @Test
    void fixedRotationPreservesLinearLocksAndClearsAngularVelocity() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            def.fixedRotation = true;
            def.motionLocks.linearZ = true;
            def.angularVelocity.x = 2.0f;
            b3BodyId body = b3CreateBody(world, def);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            assertTrue(b3Body_IsFixedRotation(body));
            assertEquals(0.0f, b3Body_GetAngularVelocity(body).x);
            assertFalse(def.motionLocks.angularX);
            b3Body_SetFixedRotation(body, false);
            assertTrue(b3Body_GetMotionLocks(body).linearZ);
            assertTrue(b3Body_GetWorldInverseRotationalInertia(body).cx.x > 0.0f);
            b3Body_SetAngularVelocity(body, new b3Vec3(3, 4, 5));
            b3Body_SetFixedRotation(body, true);
            assertEquals(0.0f, b3LengthSquared(b3Body_GetAngularVelocity(body)));
            assertEquals(0.0f, b3Body_GetWorldInverseRotationalInertia(body).cx.x);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void dryOrZeroStepBuoyancyDoesNotWakeSleepingBodies() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, def);
            b3ShapeId id = b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            b3Body_SetAwake(body, false);
            b3Shape_ApplyBuoyancy(id, b3Vec3_axisY, new b3Pos(), 1, new b3Vec3(), 0, 0, true);
            assertFalse(b3Body_IsAwake(body));
            b3World_Step(world, STEP, 2);
            b3Shape_ApplyBuoyancy(id, b3Vec3_axisY, new b3Pos(0, -2, 0), 1, new b3Vec3(), 0, 0, true);
            assertFalse(b3Body_IsAwake(body));
            b3Shape_ApplyBuoyancy(id, b3Vec3_axisY, new b3Pos(), 1, new b3Vec3(), 0, 0, false);
            assertFalse(b3Body_IsAwake(body));
            b3Shape_ApplyBuoyancy(id, b3Vec3_axisY, new b3Pos(), 1, new b3Vec3(), 0, 0, true);
            assertTrue(b3Body_IsAwake(body));
            assertThrows(IllegalArgumentException.class, () -> b3Shape_ApplyBuoyancy(id,
                    new b3Vec3(), new b3Pos(), 1, new b3Vec3(), 0, 0, true));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void fluidForcesAndRotationChangesReplayThroughExistingJournal() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(world, recording);
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            def.fixedRotation = true;
            def.angularVelocity.x = 1;
            b3BodyId body = b3CreateBody(world, def);
            b3ShapeId shape = b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            b3World_Step(world, STEP, 4);
            b3Body_SetFixedRotation(body, false);
            b3Shape_ApplyBuoyancy(shape, b3Vec3_axisY, new b3Pos(), 2, b3Vec3_axisX, 2, 1, true);
            b3Shape_ApplyWind(shape, new b3Vec3(1, 2, 3), 0.75f, 0.4f, true);
            b3World_Step(world, STEP, 4);
            b3World_StopRecording(world);
            byte[] data = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(data, data.length, 1));
            assertTrue(b3ValidateReplay(data, data.length, 4));
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    @Test
    void disabledMotorCannotReapplyWarmStartImpulse() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3MotorJointDef motor = b3DefaultMotorJointDef();
            motor.base.bodyIdA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            motor.base.bodyIdB = body;
            motor.maxVelocityForce = 50;
            motor.linearVelocity.x = 10;
            motor.maxVelocityTorque = 50;
            motor.angularVelocity.y = 5;
            b3JointId joint = b3CreateMotorJoint(world, motor);
            b3World_Step(world, STEP, 1);
            assertTrue(b3Body_GetLinearVelocity(body).x > 0);
            assertTrue(b3Body_GetAngularVelocity(body).y > 0);
            b3MotorJoint_SetMaxVelocityForce(joint, 0);
            b3MotorJoint_SetMaxVelocityTorque(joint, 0);
            b3Body_SetLinearVelocity(body, new b3Vec3());
            b3Body_SetAngularVelocity(body, new b3Vec3());
            b3World_Step(world, STEP, 1);
            assertEquals(0.0f, b3LengthSquared(b3Body_GetLinearVelocity(body)));
            assertEquals(0.0f, b3LengthSquared(b3Body_GetAngularVelocity(body)));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void sphericalMotorFollowsFrameAAndClearsTorqueOnFixedRotation() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3SphericalJointDef def = b3DefaultSphericalJointDef();
            def.base.bodyIdA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bd);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
            def.base.bodyIdB = body;
            def.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3.B3_PI);
            def.enableMotor = true;
            def.motorInFrameA = true;
            def.motorVelocity.x = 2;
            def.maxMotorTorque = 1;
            b3JointId joint = b3CreateSphericalJoint(world, def);
            b3World_Step(world, STEP, 4);
            assertTrue(b3Body_GetAngularVelocity(body).z < 0);
            assertEquals(-1.0f, b3Joint_GetConstraintTorque(joint).z, 1e-5f);
            b3Body_SetFixedRotation(body, true);
            b3World_Step(world, STEP, 4);
            assertEquals(0.0f, b3LengthSquared(b3Joint_GetConstraintTorque(joint)));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void replayPreservesTheContinuousCollisionTarget() {
        for (boolean fullRadius : new boolean[] { false, true }) {
            b3WorldDef wd = b3DefaultWorldDef();
            wd.gravity = new b3Vec3();
            wd.useFullTOIRadius = fullRadius;
            b3WorldId world = b3CreateWorld(wd);
            b3Recording recording = b3CreateRecording(64);
            try {
                b3World_StartRecording(world, recording);
                b3BodyId wall = b3CreateBody(world, b3DefaultBodyDef());
                b3CreateSphereShape(wall, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
                b3BodyDef bd = b3DefaultBodyDef();
                bd.type = b3_dynamicBody;
                bd.position.x = -2;
                bd.linearVelocity.x = 240;
                b3BodyId body = b3CreateBody(world, bd);
                b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.2f));
                b3World_Step(world, STEP, 4);
                b3World_StopRecording(world);
                assertEquals(fullRadius ? -0.7f : -0.695f, b3Body_GetPosition(body).x, 1e-6f);
                byte[] data = b3Recording_GetData(recording);
                assertTrue(b3ValidateReplay(data, data.length, 1));
                assertTrue(b3ValidateReplay(data, data.length, 4));
            } finally {
                b3DestroyWorld(world);
                b3DestroyRecording(recording);
            }
        }
    }

    @Test
    void prismaticMotorAcceleratesAFixedRotationBodyAlongTheSlider() {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(wd);
        try {
            b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
            def.base.bodyIdA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.fixedRotation = true;
            b3BodyId body = b3CreateBody(world, bd);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
            def.base.bodyIdB = body;
            def.enableMotor = true;
            def.motorSpeed = 2;
            def.maxMotorForce = 3;
            b3JointId joint = b3CreatePrismaticJoint(world, def);
            b3World_Step(world, STEP, 4);
            assertTrue(b3Body_GetLinearVelocity(body).x > 0);
            b3Vec3 force = b3Joint_GetConstraintForce(joint);
            assertEquals(3.0f, force.x, 1e-5f);
            assertEquals(0.0f, force.y);
            assertEquals(0.0f, force.z);
            assertEquals(0.0f, b3LengthSquared(b3Joint_GetConstraintTorque(joint)));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void unloadedWheelDoesNotReportItsTravelLimitAsAForce() {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(wd);
        try {
            b3WheelJointDef wheel = b3DefaultWheelJointDef();
            wheel.base.bodyIdA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bd);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
            wheel.base.bodyIdB = body;
            wheel.enableSuspensionLimit = true;
            wheel.lowerSuspensionLimit = -0.5f;
            wheel.upperSuspensionLimit = 0.5f;
            b3JointId joint = b3CreateWheelJoint(world, wheel);
            b3World_Step(world, STEP, 4);
            assertEquals(0.0f, b3LengthSquared(b3Joint_GetConstraintForce(joint)));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void secondTriangleVertexOwnsItsBoundary() {
        b3TrianglePoint point = b3ClosestPointOnTriangle(new b3Vec3(), b3Vec3_axisX, b3Vec3_axisY,
                new b3Vec3(1, 0, 1));
        assertEquals(b3_featureVertex2, point.feature);
    }

    @Test
    void extendedJointsValidateInputsAndCopyParameters() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3JointDef base = b3DefaultMoverJointDef().base;
            base.bodyIdA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            base.bodyIdB = b3CreateBody(world, bd);
            b3MoverJointDef mover = b3DefaultMoverJointDef();
            mover.base = base;
            mover.linearVelocity.x = 2;
            b3JointId id = b3CreateMoverJoint(world, mover);
            mover.linearVelocity.x = 3;
            b3MoverJoint_GetLinearVelocity(id).x = 4;
            assertEquals(2, b3MoverJoint_GetLinearVelocity(id).x);
            assertThrows(IllegalArgumentException.class, () -> b3MoverJoint_SetMaxVelocityForce(id, -1));
            assertThrows(IllegalArgumentException.class, () -> b3PogoJoint_GetImpulse(id));
            b3PogoJointDef pogo = b3DefaultPogoJointDef();
            pogo.base = base;
            pogo.normal = new b3Vec3();
            assertThrows(IllegalArgumentException.class, () -> b3CreatePogoJoint(world, pogo));
            b3TireJointDef tire = b3DefaultTireJointDef();
            tire.base = base;
            tire.halfWidth = tire.radius + 1;
            assertThrows(IllegalArgumentException.class, () -> b3CreateTireJoint(world, tire));
            assertEquals(1, b3Body_GetJointCount(base.bodyIdB));
            b3DestroyJoint(id, true);
            assertEquals(0, b3Body_GetJointCount(base.bodyIdB));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void recordingRejectsNewJointStateBeforeMutatingTheWorld() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        try {
            b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
            def.base.bodyIdA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            def.base.bodyIdB = b3CreateBody(world, bd);
            def.lockLinearX = true;
            b3JointId joint = b3CreateMotionLockJoint(world, def);
            assertTrue(b3MotionLockJoint_IsLinearLockEnabled(joint, 0));
            assertFalse(b3MotionLockJoint_IsAngularLockEnabled(joint));
            assertThrows(IllegalArgumentException.class,
                    () -> b3MotionLockJoint_EnableLinearLock(joint, 3, true));
            assertThrows(IllegalStateException.class, () -> b3World_StartRecording(world, recording));
            b3DestroyJoint(joint, true);
            b3SphericalJointDef sphere = b3DefaultSphericalJointDef();
            sphere.base = def.base;
            sphere.motorInFrameA = true;
            b3JointId spherical = b3CreateSphericalJoint(world, sphere);
            assertThrows(IllegalStateException.class, () -> b3World_StartRecording(world, recording));
            b3DestroyJoint(spherical, true);
            b3World_StartRecording(world, recording);
            assertThrows(IllegalStateException.class, () -> b3CreateSphericalJoint(world, sphere));
            assertThrows(IllegalStateException.class, () -> b3CreateMotionLockJoint(world, def));
            assertEquals(0, b3Body_GetJointCount(def.base.bodyIdB));
            b3World_StopRecording(world);
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(recording);
        }
    }

    @Test
    void tireContactTracksLocalFrameEdits() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3TireJointDef tire = b3DefaultTireJointDef();
            tire.base.bodyIdA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position.x = 1;
            tire.base.bodyIdB = b3CreateBody(world, bd);
            tire.normal = new b3Vec3(1, 0, 0);
            b3JointId joint = b3CreateTireJoint(world, tire);
            assertEquals(0.5f, b3TireJoint_GetSuspensionLength(joint));
            b3Transform frame = b3Joint_GetLocalFrameA(joint);
            frame.p.x = 0.125f;
            b3Joint_SetLocalFrameA(joint, frame);
            assertEquals(0.375f, b3TireJoint_GetSuspensionLength(joint));
            b3TireJoint_SetContact(joint, new b3Vec3(0.25f, 0, 0), tire.normal);
            assertEquals(0.25f, b3Joint_GetLocalFrameA(joint).p.x);
            assertEquals(1, b3TireJoint_GetNormal(joint).x);
            assertThrows(IllegalArgumentException.class, () -> b3TireJoint_SetBrakeForce(joint, Float.NaN));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void taskTypeNamesMatchNativeDiagnostics() {
        String[] names = {
                "pairs", "collide", "tree", "split", "solve", "finalize", "continuous", "sensors"
        };
        assertEquals(b3_taskTypeCount, names.length);
        for (int i = 0; i < names.length; ++i) {
            assertEquals(names[i], b3GetTaskTypeName(i));
        }
        assertEquals("", b3GetTaskTypeName(-1));
        assertEquals("", b3GetTaskTypeName(b3_taskTypeCount));
    }
}
