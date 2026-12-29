package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetMotionLocks;
import static org.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.box3d4j.B3.b3Body_IsAwake;
import static org.box3d4j.B3.b3Body_IsFixedRotation;
import static org.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3Body_SetFixedRotation;
import static org.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.box3d4j.B3.b3ClosestPointOnTriangle;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateMotorJoint;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultMotorJointDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3LengthSquared;
import static org.box3d4j.B3.b3MotorJoint_SetMaxVelocityForce;
import static org.box3d4j.B3.b3MotorJoint_SetMaxVelocityTorque;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.box3d4j.B3.b3Shape_ApplyWind;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3Vec3_axisX;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3World_OverlapAABB_Static;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_featureVertex2;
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
    void secondTriangleVertexOwnsItsBoundary() {
        b3TrianglePoint point = b3ClosestPointOnTriangle(new b3Vec3(), b3Vec3_axisX, b3Vec3_axisY,
                new b3Vec3(1, 0, 1));
        assertEquals(b3_featureVertex2, point.feature);
    }
}
