package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilterJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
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
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMotorForce;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetSpringForceRange;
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
import static org.ngengine.box3d4j.B3.b3Joint_GetAngularSeparation;
import static org.ngengine.box3d4j.B3.b3Joint_GetBodyA;
import static org.ngengine.box3d4j.B3.b3Joint_GetBodyB;
import static org.ngengine.box3d4j.B3.b3Joint_GetCollideConnected;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintTuning;
import static org.ngengine.box3d4j.B3.b3Joint_GetForceThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.ngengine.box3d4j.B3.b3Joint_GetLocalFrameA;
import static org.ngengine.box3d4j.B3.b3Joint_GetLocalFrameB;
import static org.ngengine.box3d4j.B3.b3Joint_GetTorqueThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_GetType;
import static org.ngengine.box3d4j.B3.b3Joint_GetUserData;
import static org.ngengine.box3d4j.B3.b3Joint_GetWorld;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3Joint_SetCollideConnected;
import static org.ngengine.box3d4j.B3.b3Joint_SetConstraintTuning;
import static org.ngengine.box3d4j.B3.b3Joint_SetForceThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameA;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameB;
import static org.ngengine.box3d4j.B3.b3Joint_SetTorqueThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_SetUserData;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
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
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetLowerLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetMotorForce;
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
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetAngle;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetLowerLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetMotorTorque;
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
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetConeAngle;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetLowerTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetMotorVelocity;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetSpringHertz;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetTargetRotation;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_GetTwistAngle;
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
import static org.ngengine.box3d4j.B3.b3WeldJoint_GetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_GetAngularHertz;
import static org.ngengine.box3d4j.B3.b3WeldJoint_GetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_GetLinearHertz;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularHertz;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearHertz;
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
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSpinTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringAngle;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_GetSteeringTorque;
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
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_distanceJoint;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_filterJoint;
import static org.ngengine.box3d4j.B3.b3_motorJoint;
import static org.ngengine.box3d4j.B3.b3_parallelJoint;
import static org.ngengine.box3d4j.B3.b3_prismaticJoint;
import static org.ngengine.box3d4j.B3.b3_revoluteJoint;
import static org.ngengine.box3d4j.B3.b3_sphericalJoint;
import static org.ngengine.box3d4j.B3.b3_weldJoint;
import static org.ngengine.box3d4j.B3.b3_wheelJoint;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of the enabled API-and-solver coverage in upstream test_joint.c.
 */
final class JointUpstreamTest {
    @Test
    void everyUpstreamJointCasePasses() {
        testParallelJoint();
        testDistanceJoint();
        testFilterJoint();
        testMotorJoint();
        testPrismaticJoint();
        testRevoluteJoint();
        testSphericalJoint();
        testWeldJoint();
        testWheelJoint();
    }

    private static Fixture createFixture() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        Fixture fixture = new Fixture();
        fixture.world = b3CreateWorld(worldDef);
        fixture.ground = b3CreateBody(fixture.world, b3DefaultBodyDef());
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
        fixture.body = b3CreateBody(fixture.world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;
        b3CreateHullShape(fixture.body, shapeDef, b3MakeCubeHull(0.5f).base);
        return fixture;
    }

    private static void setCommonFrames(b3JointDef base, Fixture fixture) {
        base.bodyIdA = fixture.ground;
        base.bodyIdB = fixture.body;
        base.localFrameA.p = new b3Vec3(0.0f, 4.0f, 0.0f);
        base.localFrameB.p = new b3Vec3();
    }

    private static void exerciseJointBase(b3JointId joint, Fixture fixture, int expectedType) {
        assertTrue(b3Joint_IsValid(joint));
        assertEquals(expectedType, b3Joint_GetType(joint));
        assertBodyIdEquals(fixture.ground, b3Joint_GetBodyA(joint));
        assertBodyIdEquals(fixture.body, b3Joint_GetBodyB(joint));
        b3WorldId actualWorld = b3Joint_GetWorld(joint);
        assertEquals(fixture.world.index1, actualWorld.index1);
        assertEquals(fixture.world.generation, actualWorld.generation);

        b3Transform originalA = b3Joint_GetLocalFrameA(joint);
        b3Transform originalB = b3Joint_GetLocalFrameB(joint);
        b3Transform frameA = new b3Transform(new b3Vec3(0.1f, 0.2f, 0.3f), b3Quat_identity);
        b3Joint_SetLocalFrameA(joint, frameA);
        assertVecEquals(frameA.p, b3Joint_GetLocalFrameA(joint).p);
        b3Transform frameB = new b3Transform(new b3Vec3(-0.4f, 0.5f, -0.6f), b3Quat_identity);
        b3Joint_SetLocalFrameB(joint, frameB);
        assertVecEquals(frameB.p, b3Joint_GetLocalFrameB(joint).p);

        b3Joint_SetCollideConnected(joint, true);
        assertTrue(b3Joint_GetCollideConnected(joint));
        b3Joint_SetCollideConnected(joint, false);
        assertFalse(b3Joint_GetCollideConnected(joint));

        Object userData = new Object();
        b3Joint_SetUserData(joint, userData);
        assertSame(userData, b3Joint_GetUserData(joint));

        b3Joint_SetConstraintTuning(joint, 90.0f, 3.0f);
        float[] hertz = new float[1];
        float[] dampingRatio = new float[1];
        b3Joint_GetConstraintTuning(joint, hertz, dampingRatio);
        assertEquals(90.0f, hertz[0]);
        assertEquals(3.0f, dampingRatio[0]);

        b3Joint_SetForceThreshold(joint, 100.0f);
        assertEquals(100.0f, b3Joint_GetForceThreshold(joint));
        b3Joint_SetTorqueThreshold(joint, 200.0f);
        assertEquals(200.0f, b3Joint_GetTorqueThreshold(joint));
        b3Joint_WakeBodies(joint);

        assertZeroVec(b3Joint_GetConstraintForce(joint));
        assertZeroVec(b3Joint_GetConstraintTorque(joint));
        assertTrue(Float.isFinite(b3Joint_GetLinearSeparation(joint)));
        // Upstream deliberately skips this call for wheel joints because joint.c asserts there.
        if (expectedType != b3_wheelJoint) {
            assertTrue(Float.isFinite(b3Joint_GetAngularSeparation(joint)));
        }

        b3Joint_SetLocalFrameA(joint, originalA);
        b3Joint_SetLocalFrameB(joint, originalB);
    }

    private static void finishJoint(b3JointId joint, Fixture fixture) {
        for (int i = 0; i < 8; ++i) {
            b3World_Step(fixture.world, 1.0f / 60.0f, 4);
        }
        b3DestroyJoint(joint, true);
        assertFalse(b3Joint_IsValid(joint));
        b3DestroyWorld(fixture.world);
    }

    private static void testParallelJoint() {
        Fixture f = createFixture();
        b3ParallelJointDef def = b3DefaultParallelJointDef();
        setCommonFrames(def.base, f);
        def.hertz = 2.0f;
        def.dampingRatio = 0.5f;
        def.maxTorque = 100.0f;
        b3JointId joint = b3CreateParallelJoint(f.world, def);
        exerciseJointBase(joint, f, b3_parallelJoint);
        b3ParallelJoint_SetSpringHertz(joint, 5.0f);
        assertEquals(5.0f, b3ParallelJoint_GetSpringHertz(joint));
        b3ParallelJoint_SetSpringDampingRatio(joint, 0.7f);
        assertEquals(0.7f, b3ParallelJoint_GetSpringDampingRatio(joint));
        b3ParallelJoint_SetMaxTorque(joint, 250.0f);
        assertEquals(250.0f, b3ParallelJoint_GetMaxTorque(joint));
        finishJoint(joint, f);
    }

    private static void testDistanceJoint() {
        Fixture f = createFixture();
        b3DistanceJointDef def = b3DefaultDistanceJointDef();
        setCommonFrames(def.base, f);
        def.length = 2.0f;
        b3JointId joint = b3CreateDistanceJoint(f.world, def);
        exerciseJointBase(joint, f, b3_distanceJoint);
        b3DistanceJoint_SetLength(joint, 3.0f);
        assertEquals(3.0f, b3DistanceJoint_GetLength(joint));
        b3DistanceJoint_EnableSpring(joint, true);
        assertTrue(b3DistanceJoint_IsSpringEnabled(joint));
        b3DistanceJoint_SetSpringForceRange(joint, -50.0f, 75.0f);
        float[] lower = new float[1];
        float[] upper = new float[1];
        b3DistanceJoint_GetSpringForceRange(joint, lower, upper);
        assertEquals(-50.0f, lower[0]);
        assertEquals(75.0f, upper[0]);
        b3DistanceJoint_SetSpringHertz(joint, 4.0f);
        assertEquals(4.0f, b3DistanceJoint_GetSpringHertz(joint));
        b3DistanceJoint_SetSpringDampingRatio(joint, 0.6f);
        assertEquals(0.6f, b3DistanceJoint_GetSpringDampingRatio(joint));
        b3DistanceJoint_EnableLimit(joint, true);
        assertTrue(b3DistanceJoint_IsLimitEnabled(joint));
        b3DistanceJoint_SetLengthRange(joint, 1.0f, 5.0f);
        assertEquals(1.0f, b3DistanceJoint_GetMinLength(joint));
        assertEquals(5.0f, b3DistanceJoint_GetMaxLength(joint));
        assertTrue(Float.isFinite(b3DistanceJoint_GetCurrentLength(joint)));
        b3DistanceJoint_EnableMotor(joint, true);
        assertTrue(b3DistanceJoint_IsMotorEnabled(joint));
        b3DistanceJoint_SetMotorSpeed(joint, 1.5f);
        assertEquals(1.5f, b3DistanceJoint_GetMotorSpeed(joint));
        b3DistanceJoint_SetMaxMotorForce(joint, 25.0f);
        assertEquals(25.0f, b3DistanceJoint_GetMaxMotorForce(joint));
        assertTrue(Float.isFinite(b3DistanceJoint_GetMotorForce(joint)));
        finishJoint(joint, f);
    }

    private static void testFilterJoint() {
        Fixture f = createFixture();
        b3FilterJointDef def = b3DefaultFilterJointDef();
        def.base.bodyIdA = f.ground;
        def.base.bodyIdB = f.body;
        b3JointId joint = b3CreateFilterJoint(f.world, def);
        exerciseJointBase(joint, f, b3_filterJoint);
        finishJoint(joint, f);
    }

    private static void testMotorJoint() {
        Fixture f = createFixture();
        b3MotorJointDef def = b3DefaultMotorJointDef();
        setCommonFrames(def.base, f);
        b3JointId joint = b3CreateMotorJoint(f.world, def);
        exerciseJointBase(joint, f, b3_motorJoint);
        b3MotorJoint_SetLinearVelocity(joint, new b3Vec3(1.0f, 2.0f, 3.0f));
        assertVecEquals(new b3Vec3(1.0f, 2.0f, 3.0f), b3MotorJoint_GetLinearVelocity(joint));
        b3MotorJoint_SetAngularVelocity(joint, new b3Vec3(0.1f, 0.2f, 0.3f));
        assertVecEquals(new b3Vec3(0.1f, 0.2f, 0.3f), b3MotorJoint_GetAngularVelocity(joint));
        b3MotorJoint_SetMaxVelocityForce(joint, 500.0f);
        assertEquals(500.0f, b3MotorJoint_GetMaxVelocityForce(joint));
        b3MotorJoint_SetMaxVelocityTorque(joint, 600.0f);
        assertEquals(600.0f, b3MotorJoint_GetMaxVelocityTorque(joint));
        b3MotorJoint_SetLinearHertz(joint, 3.0f);
        assertEquals(3.0f, b3MotorJoint_GetLinearHertz(joint));
        b3MotorJoint_SetLinearDampingRatio(joint, 0.8f);
        assertEquals(0.8f, b3MotorJoint_GetLinearDampingRatio(joint));
        b3MotorJoint_SetAngularHertz(joint, 4.0f);
        assertEquals(4.0f, b3MotorJoint_GetAngularHertz(joint));
        b3MotorJoint_SetAngularDampingRatio(joint, 0.9f);
        assertEquals(0.9f, b3MotorJoint_GetAngularDampingRatio(joint));
        b3MotorJoint_SetMaxSpringForce(joint, 700.0f);
        assertEquals(700.0f, b3MotorJoint_GetMaxSpringForce(joint));
        b3MotorJoint_SetMaxSpringTorque(joint, 800.0f);
        assertEquals(800.0f, b3MotorJoint_GetMaxSpringTorque(joint));
        finishJoint(joint, f);
    }

    private static void testPrismaticJoint() {
        Fixture f = createFixture();
        b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
        setCommonFrames(def.base, f);
        b3JointId joint = b3CreatePrismaticJoint(f.world, def);
        exerciseJointBase(joint, f, b3_prismaticJoint);
        b3PrismaticJoint_EnableSpring(joint, true);
        assertTrue(b3PrismaticJoint_IsSpringEnabled(joint));
        b3PrismaticJoint_SetSpringHertz(joint, 5.0f);
        assertEquals(5.0f, b3PrismaticJoint_GetSpringHertz(joint));
        b3PrismaticJoint_SetSpringDampingRatio(joint, 0.5f);
        assertEquals(0.5f, b3PrismaticJoint_GetSpringDampingRatio(joint));
        b3PrismaticJoint_SetTargetTranslation(joint, 1.0f);
        assertEquals(1.0f, b3PrismaticJoint_GetTargetTranslation(joint));
        b3PrismaticJoint_EnableLimit(joint, true);
        assertTrue(b3PrismaticJoint_IsLimitEnabled(joint));
        b3PrismaticJoint_SetLimits(joint, -2.0f, 2.0f);
        assertEquals(-2.0f, b3PrismaticJoint_GetLowerLimit(joint));
        assertEquals(2.0f, b3PrismaticJoint_GetUpperLimit(joint));
        b3PrismaticJoint_EnableMotor(joint, true);
        assertTrue(b3PrismaticJoint_IsMotorEnabled(joint));
        b3PrismaticJoint_SetMotorSpeed(joint, 1.5f);
        assertEquals(1.5f, b3PrismaticJoint_GetMotorSpeed(joint));
        b3PrismaticJoint_SetMaxMotorForce(joint, 30.0f);
        assertEquals(30.0f, b3PrismaticJoint_GetMaxMotorForce(joint));
        assertTrue(Float.isFinite(b3PrismaticJoint_GetMotorForce(joint)));
        assertTrue(Float.isFinite(b3PrismaticJoint_GetTranslation(joint)));
        assertTrue(Float.isFinite(b3PrismaticJoint_GetSpeed(joint)));
        finishJoint(joint, f);
    }

    private static void testRevoluteJoint() {
        Fixture f = createFixture();
        b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
        setCommonFrames(def.base, f);
        b3JointId joint = b3CreateRevoluteJoint(f.world, def);
        exerciseJointBase(joint, f, b3_revoluteJoint);
        b3RevoluteJoint_EnableSpring(joint, true);
        assertTrue(b3RevoluteJoint_IsSpringEnabled(joint));
        b3RevoluteJoint_SetSpringHertz(joint, 5.0f);
        assertEquals(5.0f, b3RevoluteJoint_GetSpringHertz(joint));
        b3RevoluteJoint_SetSpringDampingRatio(joint, 0.5f);
        assertEquals(0.5f, b3RevoluteJoint_GetSpringDampingRatio(joint));
        b3RevoluteJoint_SetTargetAngle(joint, 0.5f);
        assertEquals(0.5f, b3RevoluteJoint_GetTargetAngle(joint));
        assertTrue(Float.isFinite(b3RevoluteJoint_GetAngle(joint)));
        b3RevoluteJoint_EnableLimit(joint, true);
        assertTrue(b3RevoluteJoint_IsLimitEnabled(joint));
        b3RevoluteJoint_SetLimits(joint, -1.0f, 1.0f);
        assertEquals(-1.0f, b3RevoluteJoint_GetLowerLimit(joint));
        assertEquals(1.0f, b3RevoluteJoint_GetUpperLimit(joint));
        b3RevoluteJoint_EnableMotor(joint, true);
        assertTrue(b3RevoluteJoint_IsMotorEnabled(joint));
        b3RevoluteJoint_SetMotorSpeed(joint, 2.0f);
        assertEquals(2.0f, b3RevoluteJoint_GetMotorSpeed(joint));
        b3RevoluteJoint_SetMaxMotorTorque(joint, 40.0f);
        assertEquals(40.0f, b3RevoluteJoint_GetMaxMotorTorque(joint));
        assertTrue(Float.isFinite(b3RevoluteJoint_GetMotorTorque(joint)));
        finishJoint(joint, f);
    }

    private static void testSphericalJoint() {
        Fixture f = createFixture();
        b3SphericalJointDef def = b3DefaultSphericalJointDef();
        setCommonFrames(def.base, f);
        b3JointId joint = b3CreateSphericalJoint(f.world, def);
        exerciseJointBase(joint, f, b3_sphericalJoint);
        b3SphericalJoint_EnableConeLimit(joint, true);
        assertTrue(b3SphericalJoint_IsConeLimitEnabled(joint));
        b3SphericalJoint_SetConeLimit(joint, 0.5f);
        assertEquals(0.5f, b3SphericalJoint_GetConeLimit(joint));
        assertTrue(Float.isFinite(b3SphericalJoint_GetConeAngle(joint)));
        b3SphericalJoint_EnableTwistLimit(joint, true);
        assertTrue(b3SphericalJoint_IsTwistLimitEnabled(joint));
        b3SphericalJoint_SetTwistLimits(joint, -0.5f, 0.5f);
        assertEquals(-0.5f, b3SphericalJoint_GetLowerTwistLimit(joint));
        assertEquals(0.5f, b3SphericalJoint_GetUpperTwistLimit(joint));
        assertTrue(Float.isFinite(b3SphericalJoint_GetTwistAngle(joint)));
        b3SphericalJoint_EnableSpring(joint, true);
        assertTrue(b3SphericalJoint_IsSpringEnabled(joint));
        b3SphericalJoint_SetSpringHertz(joint, 5.0f);
        assertEquals(5.0f, b3SphericalJoint_GetSpringHertz(joint));
        b3SphericalJoint_SetSpringDampingRatio(joint, 0.5f);
        assertEquals(0.5f, b3SphericalJoint_GetSpringDampingRatio(joint));
        b3Quat target = new b3Quat(new b3Vec3(0.0f, 0.0f, 0.7071068f), 0.7071068f);
        b3SphericalJoint_SetTargetRotation(joint, target);
        b3Quat actual = b3SphericalJoint_GetTargetRotation(joint);
        assertEquals(target.v.x, actual.v.x, 1.0e-5f);
        assertEquals(target.v.y, actual.v.y, 1.0e-5f);
        assertEquals(target.v.z, actual.v.z, 1.0e-5f);
        assertEquals(target.s, actual.s, 1.0e-5f);
        b3SphericalJoint_EnableMotor(joint, true);
        assertTrue(b3SphericalJoint_IsMotorEnabled(joint));
        b3SphericalJoint_SetMotorVelocity(joint, new b3Vec3(0.1f, 0.2f, 0.3f));
        assertVecEquals(new b3Vec3(0.1f, 0.2f, 0.3f), b3SphericalJoint_GetMotorVelocity(joint));
        b3SphericalJoint_SetMaxMotorTorque(joint, 50.0f);
        assertEquals(50.0f, b3SphericalJoint_GetMaxMotorTorque(joint));
        assertNotNull(b3SphericalJoint_GetMotorTorque(joint));
        finishJoint(joint, f);
    }

    private static void testWeldJoint() {
        Fixture f = createFixture();
        b3WeldJointDef def = b3DefaultWeldJointDef();
        setCommonFrames(def.base, f);
        b3JointId joint = b3CreateWeldJoint(f.world, def);
        exerciseJointBase(joint, f, b3_weldJoint);
        b3WeldJoint_SetLinearHertz(joint, 3.0f);
        assertEquals(3.0f, b3WeldJoint_GetLinearHertz(joint));
        b3WeldJoint_SetLinearDampingRatio(joint, 0.5f);
        assertEquals(0.5f, b3WeldJoint_GetLinearDampingRatio(joint));
        b3WeldJoint_SetAngularHertz(joint, 4.0f);
        assertEquals(4.0f, b3WeldJoint_GetAngularHertz(joint));
        b3WeldJoint_SetAngularDampingRatio(joint, 0.7f);
        assertEquals(0.7f, b3WeldJoint_GetAngularDampingRatio(joint));
        finishJoint(joint, f);
    }

    private static void testWheelJoint() {
        Fixture f = createFixture();
        b3WheelJointDef def = b3DefaultWheelJointDef();
        setCommonFrames(def.base, f);
        b3JointId joint = b3CreateWheelJoint(f.world, def);
        exerciseJointBase(joint, f, b3_wheelJoint);
        b3WheelJoint_EnableSuspension(joint, true);
        assertTrue(b3WheelJoint_IsSuspensionEnabled(joint));
        b3WheelJoint_SetSuspensionHertz(joint, 5.0f);
        assertEquals(5.0f, b3WheelJoint_GetSuspensionHertz(joint));
        b3WheelJoint_SetSuspensionDampingRatio(joint, 0.5f);
        assertEquals(0.5f, b3WheelJoint_GetSuspensionDampingRatio(joint));
        b3WheelJoint_EnableSuspensionLimit(joint, true);
        assertTrue(b3WheelJoint_IsSuspensionLimitEnabled(joint));
        b3WheelJoint_SetSuspensionLimits(joint, -1.0f, 1.0f);
        assertEquals(-1.0f, b3WheelJoint_GetLowerSuspensionLimit(joint));
        assertEquals(1.0f, b3WheelJoint_GetUpperSuspensionLimit(joint));
        b3WheelJoint_EnableSpinMotor(joint, true);
        assertTrue(b3WheelJoint_IsSpinMotorEnabled(joint));
        b3WheelJoint_SetSpinMotorSpeed(joint, 6.0f);
        assertEquals(6.0f, b3WheelJoint_GetSpinMotorSpeed(joint));
        b3WheelJoint_SetMaxSpinTorque(joint, 35.0f);
        assertEquals(35.0f, b3WheelJoint_GetMaxSpinTorque(joint));
        assertTrue(Float.isFinite(b3WheelJoint_GetSpinSpeed(joint)));
        assertTrue(Float.isFinite(b3WheelJoint_GetSpinTorque(joint)));
        b3WheelJoint_EnableSteering(joint, true);
        assertTrue(b3WheelJoint_IsSteeringEnabled(joint));
        b3WheelJoint_SetSteeringHertz(joint, 7.0f);
        assertEquals(7.0f, b3WheelJoint_GetSteeringHertz(joint));
        b3WheelJoint_SetSteeringDampingRatio(joint, 0.8f);
        assertEquals(0.8f, b3WheelJoint_GetSteeringDampingRatio(joint));
        b3WheelJoint_SetMaxSteeringTorque(joint, 45.0f);
        assertEquals(45.0f, b3WheelJoint_GetMaxSteeringTorque(joint));
        b3WheelJoint_EnableSteeringLimit(joint, true);
        assertTrue(b3WheelJoint_IsSteeringLimitEnabled(joint));
        b3WheelJoint_SetSteeringLimits(joint, -0.6f, 0.6f);
        assertEquals(-0.6f, b3WheelJoint_GetLowerSteeringLimit(joint));
        assertEquals(0.6f, b3WheelJoint_GetUpperSteeringLimit(joint));
        b3WheelJoint_SetTargetSteeringAngle(joint, 0.25f);
        assertEquals(0.25f, b3WheelJoint_GetTargetSteeringAngle(joint));
        assertTrue(Float.isFinite(b3WheelJoint_GetSteeringAngle(joint)));
        assertTrue(Float.isFinite(b3WheelJoint_GetSteeringTorque(joint)));
        finishJoint(joint, f);
    }

    private static void assertVecEquals(b3Vec3 expected, b3Vec3 actual) {
        assertEquals(expected.x, actual.x);
        assertEquals(expected.y, actual.y);
        assertEquals(expected.z, actual.z);
    }

    private static void assertZeroVec(b3Vec3 actual) {
        assertTrue(Float.isFinite(actual.x));
        assertTrue(Float.isFinite(actual.y));
        assertTrue(Float.isFinite(actual.z));
        assertEquals(0.0f, b3Length(actual), 0.0f);
    }

    private static void assertBodyIdEquals(b3BodyId expected, b3BodyId actual) {
        assertEquals(expected.index1, actual.index1);
        assertEquals(expected.world0, actual.world0);
        assertEquals(expected.generation, actual.generation);
    }

    private static final class Fixture {
        b3WorldId world;
        b3BodyId ground;
        b3BodyId body;
    }
}
