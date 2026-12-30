package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Body_GetJointCount;
import static org.ngengine.box3d4j.B3.b3Body_GetJoints;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetCurrentLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMaxLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMinLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetSpringHertz;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_IsLimitEnabled;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_IsMotorEnabled;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_IsSpringEnabled;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetLengthRange;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringForceRange;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3Joint_GetBodyA;
import static org.ngengine.box3d4j.B3.b3Joint_GetBodyB;
import static org.ngengine.box3d4j.B3.b3Joint_GetType;
import static org.ngengine.box3d4j.B3.b3Joint_GetUserData;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3Joint_SetCollideConnected;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetAngularHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetLinearHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetMaxSpringForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetMaxSpringTorque;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetMaxVelocityForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_GetMaxVelocityTorque;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetLinearHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringTorque;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxVelocityForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxVelocityTorque;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_GetMaxTorque;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_GetSpringHertz;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetMaxTorque;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3StoreJointId;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_distanceJoint;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class WorldDistanceJointTest {
    @Test
    void defaultsLifecycleAndDistanceApi() {
        b3DistanceJointDef def = b3DefaultDistanceJointDef();
        assertEquals(1.0f, def.length);
        assertEquals(-Float.MAX_VALUE, def.lowerSpringForce);
        assertEquals(Float.MAX_VALUE, def.upperSpringForce);
        assertEquals(60.0f, def.base.constraintHertz);
        assertEquals(2.0f, def.base.constraintDampingRatio);

        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(2.0f, 0.0f, 0.0f);
            b3BodyId b = b3CreateBody(world, bodyDef);
            def.base.bodyIdA = a;
            def.base.bodyIdB = b;
            Object marker = new Object();
            def.base.userData = marker;
            b3JointId joint = b3CreateDistanceJoint(world, def);

            assertTrue(b3Joint_IsValid(joint));
            assertEquals(b3_distanceJoint, b3Joint_GetType(joint));
            assertBodyIdEquals(a, b3Joint_GetBodyA(joint));
            assertBodyIdEquals(b, b3Joint_GetBodyB(joint));
            assertSame(marker, b3Joint_GetUserData(joint));
            assertEquals(1, b3Body_GetJointCount(a));
            assertEquals(1, b3Body_GetJointCount(b));
            b3JointId[] joints = new b3JointId[1];
            assertEquals(1, b3Body_GetJoints(b, joints, 1));
            assertEquals(b3StoreJointId(joint), b3StoreJointId(joints[0]));

            b3DistanceJoint_SetLength(joint, 3.0f);
            b3DistanceJoint_EnableSpring(joint, true);
            b3DistanceJoint_SetSpringForceRange(joint, -4.0f, 5.0f);
            b3DistanceJoint_SetSpringHertz(joint, 6.0f);
            b3DistanceJoint_SetSpringDampingRatio(joint, 0.7f);
            b3DistanceJoint_EnableLimit(joint, true);
            b3DistanceJoint_SetLengthRange(joint, 0.5f, 4.0f);
            b3DistanceJoint_EnableMotor(joint, true);
            b3DistanceJoint_SetMotorSpeed(joint, 2.0f);
            b3DistanceJoint_SetMaxMotorForce(joint, 9.0f);
            assertAll(
                    () -> assertEquals(3.0f, b3DistanceJoint_GetLength(joint)),
                    () -> assertTrue(b3DistanceJoint_IsSpringEnabled(joint)),
                    () -> assertEquals(6.0f, b3DistanceJoint_GetSpringHertz(joint)),
                    () -> assertEquals(0.7f, b3DistanceJoint_GetSpringDampingRatio(joint)),
                    () -> assertTrue(b3DistanceJoint_IsLimitEnabled(joint)),
                    () -> assertEquals(0.5f, b3DistanceJoint_GetMinLength(joint)),
                    () -> assertEquals(4.0f, b3DistanceJoint_GetMaxLength(joint)),
                    () -> assertEquals(2.0f, b3DistanceJoint_GetCurrentLength(joint)),
                    () -> assertTrue(b3DistanceJoint_IsMotorEnabled(joint)),
                    () -> assertEquals(2.0f, b3DistanceJoint_GetMotorSpeed(joint)),
                    () -> assertEquals(9.0f, b3DistanceJoint_GetMaxMotorForce(joint)));

            b3DestroyJoint(joint, true);
            assertFalse(b3Joint_IsValid(joint));
            assertEquals(0, b3Body_GetJointCount(a));
            assertEquals(0, b3Body_GetJointCount(b));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void nonCollidingJointRemovesAndRestoresBodyContacts() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId a = b3CreateBody(world, bodyDef);
            bodyDef.position = new b3Pos(1.0f, 0.0f, 0.0f);
            b3BodyId b = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
            b3CreateSphereShape(a, shapeDef, sphere);
            b3CreateSphereShape(b, shapeDef, sphere);
            b3World_Step(world, 0.0f, 1);
            assertEquals(1, b3Body_GetContactCapacity(a));

            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = a;
            jointDef.base.bodyIdB = b;
            b3JointId joint = b3CreateDistanceJoint(world, jointDef);
            assertEquals(0, b3Body_GetContactCapacity(a));

            b3Joint_SetCollideConnected(joint, true);
            b3World_Step(world, 0.0f, 1);
            assertEquals(1, b3Body_GetContactCapacity(a));
            b3Joint_SetCollideConnected(joint, false);
            assertEquals(0, b3Body_GetContactCapacity(a));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void motorJointApiCopiesVectorsAndClampsSpringLimits() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId b = b3CreateBody(world, bd);
            b3MotorJointDef def = b3DefaultMotorJointDef();
            def.base.bodyIdA = a;
            def.base.bodyIdB = b;
            b3JointId joint = b3CreateMotorJoint(world, def);
            b3Vec3 linear = new b3Vec3(1, 2, 3);
            b3Vec3 angular = new b3Vec3(4, 5, 6);
            b3MotorJoint_SetLinearVelocity(joint, linear);
            b3MotorJoint_SetAngularVelocity(joint, angular);
            linear.set(0, 0, 0);
            angular.set(0, 0, 0);
            b3MotorJoint_SetMaxVelocityForce(joint, 7);
            b3MotorJoint_SetMaxVelocityTorque(joint, 8);
            b3MotorJoint_SetLinearHertz(joint, 9);
            b3MotorJoint_SetLinearDampingRatio(joint, .5f);
            b3MotorJoint_SetAngularHertz(joint, 10);
            b3MotorJoint_SetAngularDampingRatio(joint, .6f);
            b3MotorJoint_SetMaxSpringForce(joint, -1);
            b3MotorJoint_SetMaxSpringTorque(joint, -2);
            assertAll(() -> assertEquals(1, b3MotorJoint_GetLinearVelocity(joint).x),
                    () -> assertEquals(6, b3MotorJoint_GetAngularVelocity(joint).z),
                    () -> assertEquals(7, b3MotorJoint_GetMaxVelocityForce(joint)),
                    () -> assertEquals(8, b3MotorJoint_GetMaxVelocityTorque(joint)),
                    () -> assertEquals(9, b3MotorJoint_GetLinearHertz(joint)),
                    () -> assertEquals(.5f, b3MotorJoint_GetLinearDampingRatio(joint)),
                    () -> assertEquals(10, b3MotorJoint_GetAngularHertz(joint)),
                    () -> assertEquals(.6f, b3MotorJoint_GetAngularDampingRatio(joint)),
                    () -> assertEquals(0, b3MotorJoint_GetMaxSpringForce(joint)),
                    () -> assertEquals(0, b3MotorJoint_GetMaxSpringTorque(joint)));
            b3ParallelJointDef parallelDef = b3DefaultParallelJointDef();
            parallelDef.base.bodyIdA = a;
            parallelDef.base.bodyIdB = b;
            b3JointId parallel = b3CreateParallelJoint(world, parallelDef);
            b3ParallelJoint_SetSpringHertz(parallel, 3);
            b3ParallelJoint_SetSpringDampingRatio(parallel, .4f);
            b3ParallelJoint_SetMaxTorque(parallel, 11);
            assertAll(() -> assertEquals(3, b3ParallelJoint_GetSpringHertz(parallel)),
                    () -> assertEquals(.4f, b3ParallelJoint_GetSpringDampingRatio(parallel)),
                    () -> assertEquals(11, b3ParallelJoint_GetMaxTorque(parallel)));
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void assertBodyIdEquals(b3BodyId expected, b3BodyId actual) {
        assertEquals(expected.index1, actual.index1);
        assertEquals(expected.world0, actual.world0);
        assertEquals(expected.generation, actual.generation);
    }
}
