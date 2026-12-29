package org.box3d4j;

import org.junit.jupiter.api.Test;

import static org.box3d4j.B3.*;
import static org.junit.jupiter.api.Assertions.*;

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
                () -> assertEquals(9.0f, b3DistanceJoint_GetMaxMotorForce(joint))
            );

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
        b3WorldId world=b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a=b3CreateBody(world,b3DefaultBodyDef());b3BodyDef bd=b3DefaultBodyDef();bd.type=b3_dynamicBody;b3BodyId b=b3CreateBody(world,bd);
            b3MotorJointDef def=b3DefaultMotorJointDef();def.base.bodyIdA=a;def.base.bodyIdB=b;b3JointId joint=b3CreateMotorJoint(world,def);
            b3Vec3 linear=new b3Vec3(1,2,3),angular=new b3Vec3(4,5,6);b3MotorJoint_SetLinearVelocity(joint,linear);b3MotorJoint_SetAngularVelocity(joint,angular);linear.set(0,0,0);angular.set(0,0,0);
            b3MotorJoint_SetMaxVelocityForce(joint,7);b3MotorJoint_SetMaxVelocityTorque(joint,8);b3MotorJoint_SetLinearHertz(joint,9);b3MotorJoint_SetLinearDampingRatio(joint,.5f);b3MotorJoint_SetAngularHertz(joint,10);b3MotorJoint_SetAngularDampingRatio(joint,.6f);b3MotorJoint_SetMaxSpringForce(joint,-1);b3MotorJoint_SetMaxSpringTorque(joint,-2);
            assertAll(() -> assertEquals(1,b3MotorJoint_GetLinearVelocity(joint).x),() -> assertEquals(6,b3MotorJoint_GetAngularVelocity(joint).z),() -> assertEquals(7,b3MotorJoint_GetMaxVelocityForce(joint)),() -> assertEquals(8,b3MotorJoint_GetMaxVelocityTorque(joint)),() -> assertEquals(9,b3MotorJoint_GetLinearHertz(joint)),() -> assertEquals(.5f,b3MotorJoint_GetLinearDampingRatio(joint)),() -> assertEquals(10,b3MotorJoint_GetAngularHertz(joint)),() -> assertEquals(.6f,b3MotorJoint_GetAngularDampingRatio(joint)),() -> assertEquals(0,b3MotorJoint_GetMaxSpringForce(joint)),() -> assertEquals(0,b3MotorJoint_GetMaxSpringTorque(joint)));
            b3ParallelJointDef parallelDef=b3DefaultParallelJointDef();parallelDef.base.bodyIdA=a;parallelDef.base.bodyIdB=b;b3JointId parallel=b3CreateParallelJoint(world,parallelDef);b3ParallelJoint_SetSpringHertz(parallel,3);b3ParallelJoint_SetSpringDampingRatio(parallel,.4f);b3ParallelJoint_SetMaxTorque(parallel,11);assertAll(() -> assertEquals(3,b3ParallelJoint_GetSpringHertz(parallel)),() -> assertEquals(.4f,b3ParallelJoint_GetSpringDampingRatio(parallel)),() -> assertEquals(11,b3ParallelJoint_GetMaxTorque(parallel)));
        } finally {b3DestroyWorld(world);}
    }

    private static void assertBodyIdEquals(b3BodyId expected,b3BodyId actual){assertEquals(expected.index1,actual.index1);assertEquals(expected.world0,actual.world0);assertEquals(expected.generation,actual.generation);}
}
