package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetLowerLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetSpeed;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetTargetTranslation;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetTranslation;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetUpperLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_IsLimitEnabled;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_IsMotorEnabled;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_IsSpringEnabled;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetTargetTranslation;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetLowerLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetSpringHertz;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetTargetAngle;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetUpperLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_IsLimitEnabled;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_IsMotorEnabled;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_IsSpringEnabled;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetTargetAngle;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetLowerTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetMotorVelocity;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetSpringHertz;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetTargetRotation;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetUpperTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_IsConeLimitEnabled;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_IsMotorEnabled;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_IsSpringEnabled;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_IsTwistLimitEnabled;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMotorVelocity;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTargetRotation;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTwistLimits;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSpinMotor;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteering;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteeringLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspension;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspensionLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetLowerSteeringLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetLowerSuspensionLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetMaxSpinTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetMaxSteeringTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSpinMotorSpeed;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSpinSpeed;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringAngle;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSuspensionDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSuspensionHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetTargetSteeringAngle;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetUpperSteeringLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetUpperSuspensionLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_IsSpinMotorEnabled;
import static org.ngengine.box3d4j.B3.b3WheelJoint_IsSteeringEnabled;
import static org.ngengine.box3d4j.B3.b3WheelJoint_IsSteeringLimitEnabled;
import static org.ngengine.box3d4j.B3.b3WheelJoint_IsSuspensionEnabled;
import static org.ngengine.box3d4j.B3.b3WheelJoint_IsSuspensionLimitEnabled;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetMaxSpinTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetMaxSteeringTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSpinMotorSpeed;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringLimits;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionLimits;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetTargetSteeringAngle;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class WorldSphericalJointTest {
    @Test
    void definitionAndApiFollowNativeClampsAndCopySemantics() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(w, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId b = b3CreateBody(w, bd);
            b3SphericalJointDef d = b3DefaultSphericalJointDef();
            d.base.bodyIdA = a;
            d.base.bodyIdB = b;
            d.coneAngle = .75f * B3_PI;
            d.lowerTwistAngle = .8f * B3_PI;
            d.upperTwistAngle = -.8f * B3_PI;
            b3JointId j = b3CreateSphericalJoint(w, d);
            assertEquals(.5f * B3_PI, b3SphericalJoint_GetConeLimit(j));
            assertEquals(-.8f * B3_PI, b3SphericalJoint_GetLowerTwistLimit(j));
            assertEquals(.8f * B3_PI, b3SphericalJoint_GetUpperTwistLimit(j));
            b3SphericalJoint_EnableConeLimit(j, true);
            b3SphericalJoint_EnableTwistLimit(j, true);
            b3SphericalJoint_EnableSpring(j, true);
            b3SphericalJoint_EnableMotor(j, true);
            b3SphericalJoint_SetConeLimit(j, .3f);
            b3SphericalJoint_SetTwistLimits(j, 4, -4);
            b3SphericalJoint_SetSpringHertz(j, 5);
            b3SphericalJoint_SetSpringDampingRatio(j, .6f);
            b3Quat target = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .2f);
            b3SphericalJoint_SetTargetRotation(j, target);
            target.s = 0;
            b3Vec3 velocity = new b3Vec3(1, 2, 3);
            b3SphericalJoint_SetMotorVelocity(j, velocity);
            velocity.set(0, 0, 0);
            b3SphericalJoint_SetMaxMotorTorque(j, 9);
            assertAll(() -> assertTrue(b3SphericalJoint_IsConeLimitEnabled(j)),
                    () -> assertTrue(b3SphericalJoint_IsTwistLimitEnabled(j)),
                    () -> assertTrue(b3SphericalJoint_IsSpringEnabled(j)),
                    () -> assertTrue(b3SphericalJoint_IsMotorEnabled(j)),
                    () -> assertEquals(.3f, b3SphericalJoint_GetConeLimit(j)),
                    () -> assertEquals(-.99f * B3_PI, b3SphericalJoint_GetLowerTwistLimit(j)),
                    () -> assertEquals(.99f * B3_PI, b3SphericalJoint_GetUpperTwistLimit(j)),
                    () -> assertEquals(5, b3SphericalJoint_GetSpringHertz(j)),
                    () -> assertEquals(.6f, b3SphericalJoint_GetSpringDampingRatio(j)),
                    () -> assertNotEquals(0, b3SphericalJoint_GetTargetRotation(j).s),
                    () -> assertEquals(3, b3SphericalJoint_GetMotorVelocity(j).z),
                    () -> assertEquals(9, b3SphericalJoint_GetMaxMotorTorque(j)));
        } finally {
            b3DestroyWorld(w);
        }
    }

    @Test
    void revoluteDefinitionAndApiClampLikeNative() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(w, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId b = b3CreateBody(w, bd);
            b3RevoluteJointDef d = b3DefaultRevoluteJointDef();
            d.base.bodyIdA = a;
            d.base.bodyIdB = b;
            d.targetAngle = 4;
            d.lowerAngle = 4;
            d.upperAngle = -4;
            b3JointId j = b3CreateRevoluteJoint(w, d);
            assertEquals(B3_PI, b3RevoluteJoint_GetTargetAngle(j));
            assertEquals(-.99f * B3_PI, b3RevoluteJoint_GetLowerLimit(j));
            assertEquals(.99f * B3_PI, b3RevoluteJoint_GetUpperLimit(j));
            b3RevoluteJoint_EnableSpring(j, true);
            b3RevoluteJoint_SetSpringHertz(j, 3);
            b3RevoluteJoint_SetSpringDampingRatio(j, .5f);
            b3RevoluteJoint_SetTargetAngle(j, .2f);
            b3RevoluteJoint_EnableLimit(j, true);
            b3RevoluteJoint_SetLimits(j, .4f, -.3f);
            b3RevoluteJoint_EnableMotor(j, true);
            b3RevoluteJoint_SetMotorSpeed(j, 2);
            b3RevoluteJoint_SetMaxMotorTorque(j, 8);
            assertAll(() -> assertTrue(b3RevoluteJoint_IsSpringEnabled(j)),
                    () -> assertEquals(3, b3RevoluteJoint_GetSpringHertz(j)),
                    () -> assertEquals(.5f, b3RevoluteJoint_GetSpringDampingRatio(j)),
                    () -> assertEquals(.2f, b3RevoluteJoint_GetTargetAngle(j)),
                    () -> assertTrue(b3RevoluteJoint_IsLimitEnabled(j)),
                    () -> assertEquals(-.3f, b3RevoluteJoint_GetLowerLimit(j)),
                    () -> assertEquals(.4f, b3RevoluteJoint_GetUpperLimit(j)),
                    () -> assertTrue(b3RevoluteJoint_IsMotorEnabled(j)),
                    () -> assertEquals(2, b3RevoluteJoint_GetMotorSpeed(j)),
                    () -> assertEquals(8, b3RevoluteJoint_GetMaxMotorTorque(j)));
        } finally {
            b3DestroyWorld(w);
        }
    }

    @Test
    void prismaticDefinitionAndApiExposeTranslationAndSpeed() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(w, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(1, 0, 0);
            b3BodyId b = b3CreateBody(w, bd);
            b3PrismaticJointDef d = b3DefaultPrismaticJointDef();
            d.base.bodyIdA = a;
            d.base.bodyIdB = b;
            b3JointId j = b3CreatePrismaticJoint(w, d);
            assertEquals(1, b3PrismaticJoint_GetTranslation(j));
            b3Body_SetLinearVelocity(b, new b3Vec3(2, 0, 0));
            assertEquals(2, b3PrismaticJoint_GetSpeed(j));
            b3PrismaticJoint_EnableSpring(j, true);
            b3PrismaticJoint_SetSpringHertz(j, 3);
            b3PrismaticJoint_SetSpringDampingRatio(j, .4f);
            b3PrismaticJoint_SetTargetTranslation(j, .2f);
            b3PrismaticJoint_EnableLimit(j, true);
            b3PrismaticJoint_SetLimits(j, .5f, -.3f);
            b3PrismaticJoint_EnableMotor(j, true);
            b3PrismaticJoint_SetMotorSpeed(j, -1);
            b3PrismaticJoint_SetMaxMotorForce(j, 7);
            assertAll(() -> assertTrue(b3PrismaticJoint_IsSpringEnabled(j)),
                    () -> assertEquals(3, b3PrismaticJoint_GetSpringHertz(j)),
                    () -> assertEquals(.4f, b3PrismaticJoint_GetSpringDampingRatio(j)),
                    () -> assertEquals(.2f, b3PrismaticJoint_GetTargetTranslation(j)),
                    () -> assertTrue(b3PrismaticJoint_IsLimitEnabled(j)),
                    () -> assertEquals(-.3f, b3PrismaticJoint_GetLowerLimit(j)),
                    () -> assertEquals(.5f, b3PrismaticJoint_GetUpperLimit(j)),
                    () -> assertTrue(b3PrismaticJoint_IsMotorEnabled(j)),
                    () -> assertEquals(-1, b3PrismaticJoint_GetMotorSpeed(j)),
                    () -> assertEquals(7, b3PrismaticJoint_GetMaxMotorForce(j)));
        } finally {
            b3DestroyWorld(w);
        }
    }

    @Test
    void wheelDefinitionAndApiExposeSuspensionSpinAndSteering() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId a = b3CreateBody(w, b3DefaultBodyDef());
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, .2f);
            b3BodyId b = b3CreateBody(w, bd);
            b3WheelJointDef d = b3DefaultWheelJointDef();
            assertTrue(d.enableSuspensionSpring);
            assertEquals(1, d.suspensionHertz);
            assertEquals(.7f, d.suspensionDampingRatio);
            d.base.bodyIdA = a;
            d.base.bodyIdB = b;
            b3JointId j = b3CreateWheelJoint(w, d);
            b3Body_SetAngularVelocity(b, b3RotateVector(bd.rotation, b3MulSV(2, b3Vec3_axisZ)));
            assertEquals(2, b3WheelJoint_GetSpinSpeed(j), 1e-6f);
            b3WheelJoint_EnableSuspension(j, false);
            b3WheelJoint_SetSuspensionHertz(j, 3);
            b3WheelJoint_SetSuspensionDampingRatio(j, .4f);
            b3WheelJoint_EnableSuspensionLimit(j, true);
            b3WheelJoint_SetSuspensionLimits(j, -.3f, .5f);
            b3WheelJoint_EnableSpinMotor(j, true);
            b3WheelJoint_SetSpinMotorSpeed(j, -1);
            b3WheelJoint_SetMaxSpinTorque(j, 7);
            b3WheelJoint_EnableSteering(j, true);
            b3WheelJoint_SetSteeringHertz(j, 4);
            b3WheelJoint_SetSteeringDampingRatio(j, .6f);
            b3WheelJoint_SetMaxSteeringTorque(j, 8);
            b3WheelJoint_EnableSteeringLimit(j, true);
            b3WheelJoint_SetSteeringLimits(j, -.2f, .3f);
            b3WheelJoint_SetTargetSteeringAngle(j, .1f);
            assertAll(() -> assertFalse(b3WheelJoint_IsSuspensionEnabled(j)),
                    () -> assertEquals(3, b3WheelJoint_GetSuspensionHertz(j)),
                    () -> assertEquals(.4f, b3WheelJoint_GetSuspensionDampingRatio(j)),
                    () -> assertTrue(b3WheelJoint_IsSuspensionLimitEnabled(j)),
                    () -> assertEquals(-.3f, b3WheelJoint_GetLowerSuspensionLimit(j)),
                    () -> assertEquals(.5f, b3WheelJoint_GetUpperSuspensionLimit(j)),
                    () -> assertTrue(b3WheelJoint_IsSpinMotorEnabled(j)),
                    () -> assertEquals(-1, b3WheelJoint_GetSpinMotorSpeed(j)),
                    () -> assertEquals(7, b3WheelJoint_GetMaxSpinTorque(j)),
                    () -> assertTrue(b3WheelJoint_IsSteeringEnabled(j)),
                    () -> assertEquals(4, b3WheelJoint_GetSteeringHertz(j)),
                    () -> assertEquals(.6f, b3WheelJoint_GetSteeringDampingRatio(j)),
                    () -> assertEquals(8, b3WheelJoint_GetMaxSteeringTorque(j)),
                    () -> assertTrue(b3WheelJoint_IsSteeringLimitEnabled(j)),
                    () -> assertEquals(-.2f, b3WheelJoint_GetLowerSteeringLimit(j)),
                    () -> assertEquals(.3f, b3WheelJoint_GetUpperSteeringLimit(j)),
                    () -> assertEquals(.1f, b3WheelJoint_GetTargetSteeringAngle(j)),
                    () -> assertEquals(.2f, b3WheelJoint_GetSteeringAngle(j), 3e-3f));
        } finally {
            b3DestroyWorld(w);
        }
    }
}
