package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetJointCount;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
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
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMaxLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMinLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetSpringForceRange;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_GetSpringHertz;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetLengthRange;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringForceRange;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3Joint_GetCollideConnected;
import static org.ngengine.box3d4j.B3.b3Joint_GetConstraintTuning;
import static org.ngengine.box3d4j.B3.b3Joint_GetForceThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_GetLocalFrameA;
import static org.ngengine.box3d4j.B3.b3Joint_GetLocalFrameB;
import static org.ngengine.box3d4j.B3.b3Joint_GetTorqueThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_SetCollideConnected;
import static org.ngengine.box3d4j.B3.b3Joint_SetConstraintTuning;
import static org.ngengine.box3d4j.B3.b3Joint_SetForceThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameA;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameB;
import static org.ngengine.box3d4j.B3.b3Joint_SetTorqueThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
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
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetMaxTorque;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetTargetTranslation;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetTargetAngle;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMotorVelocity;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTargetRotation;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTwistLimits;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularHertz;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSpinMotor;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteering;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteeringLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspension;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspensionLimit;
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
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

final class JointLifecycleRecordingParityTest {
    @Test
    void jointLifecycleAndGenericMutationJournalMatchesNativeAndReplaysBothWays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path nativeFile = output.resolve("joint-lifecycle-native.b3r");
        Path javaFile = output.resolve("joint-lifecycle-java.b3r");
        Path executable = output.resolve("box3d_joint_lifecycle_recording_probe");
        Files.createDirectories(output);
        compile(root, executable);

        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        Process process = new ProcessBuilder(executable.toString(), nativeFile.toString(),
                Integer.toString(world.index1), Integer.toString(world.generation))
                .directory(root.toFile()).redirectErrorStream(true).start();
        String generated = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), generated);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BodyId bodyA = b3CreateBody(world, bodyDef);
        bodyDef.position = new b3Pos(2.0f, 0.5f, -1.0f);
        b3BodyId bodyB = b3CreateBody(world, bodyDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(world, recording);
            b3JointId distance = exerciseJoints(world, bodyA, bodyB);
            b3World_Step(world, 0.0f, 1);
            b3World_StopRecording(world);

            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            assertEquals(Integer.toString(javaBytes.length), generated);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            assertEquals(8, b3Body_GetJointCount(bodyA));
            assertEquals(8, b3Body_GetJointCount(bodyB));
            assertTrue(b3Joint_GetCollideConnected(distance));
            assertTransform(new b3Transform(new b3Vec3(0.7f, -0.8f, 0.9f), b3Quat_identity),
                    b3Joint_GetLocalFrameA(distance));
            assertTransform(new b3Transform(new b3Vec3(-1.0f, 1.1f, -1.2f), b3Quat_identity),
                    b3Joint_GetLocalFrameB(distance));
            float[] hertz = new float[1];
            float[] damping = new float[1];
            b3Joint_GetConstraintTuning(distance, hertz, damping);
            assertEquals(7.0f, hertz[0]);
            assertEquals(0.35f, damping[0]);
            assertEquals(8.0f, b3Joint_GetForceThreshold(distance));
            assertEquals(9.0f, b3Joint_GetTorqueThreshold(distance));
            assertEquals(2.5f, b3DistanceJoint_GetLength(distance));
            assertEquals(-6.0f, springForce(distance, true));
            assertEquals(7.0f, springForce(distance, false));
            assertEquals(6.5f, b3DistanceJoint_GetSpringHertz(distance));
            assertEquals(0.75f, b3DistanceJoint_GetSpringDampingRatio(distance));
            assertEquals(1.25f, b3DistanceJoint_GetMinLength(distance));
            assertEquals(4.25f, b3DistanceJoint_GetMaxLength(distance));
            assertEquals(-1.5f, b3DistanceJoint_GetMotorSpeed(distance));
            assertEquals(18.0f, b3DistanceJoint_GetMaxMotorForce(distance));
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1), "native bytes");
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 1), "java bytes");

            assertTrue(b3SaveRecordingToFile(recording, javaFile.toString()));
            process = new ProcessBuilder(executable.toString(), "validate", javaFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8)
                    .trim();
            assertEquals(0, process.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    private static b3JointId exerciseJoints(b3WorldId world, b3BodyId bodyA, b3BodyId bodyB) {
        b3ParallelJointDef parallelDef = b3DefaultParallelJointDef();
        setBase(parallelDef.base, bodyA, bodyB);
        parallelDef.hertz = 2.0f;
        parallelDef.dampingRatio = 0.4f;
        parallelDef.maxTorque = 3.0f;
        b3JointId parallel = b3CreateParallelJoint(world, parallelDef);

        b3DistanceJointDef distanceDef = b3DefaultDistanceJointDef();
        setBase(distanceDef.base, bodyA, bodyB);
        distanceDef.length = 2.0f;
        distanceDef.enableSpring = true;
        distanceDef.lowerSpringForce = -4.0f;
        distanceDef.upperSpringForce = 5.0f;
        distanceDef.hertz = 3.0f;
        distanceDef.dampingRatio = 0.6f;
        distanceDef.enableLimit = true;
        distanceDef.minLength = 1.0f;
        distanceDef.maxLength = 3.0f;
        distanceDef.enableMotor = true;
        distanceDef.maxMotorForce = 4.0f;
        distanceDef.motorSpeed = 0.2f;
        b3JointId distance = b3CreateDistanceJoint(world, distanceDef);

        b3FilterJointDef filterDef = b3DefaultFilterJointDef();
        setBase(filterDef.base, bodyA, bodyB);
        b3JointId filter = b3CreateFilterJoint(world, filterDef);

        b3MotorJointDef motorDef = b3DefaultMotorJointDef();
        setBase(motorDef.base, bodyA, bodyB);
        motorDef.linearVelocity = new b3Vec3(1.0f, -2.0f, 3.0f);
        motorDef.maxVelocityForce = 6.0f;
        motorDef.angularVelocity = new b3Vec3(-0.25f, 0.5f, -0.75f);
        motorDef.maxVelocityTorque = 7.0f;
        motorDef.linearHertz = 3.5f;
        motorDef.linearDampingRatio = 0.3f;
        motorDef.maxSpringForce = 8.0f;
        motorDef.angularHertz = 4.5f;
        motorDef.angularDampingRatio = 0.4f;
        motorDef.maxSpringTorque = 9.0f;
        b3JointId motor = b3CreateMotorJoint(world, motorDef);

        b3PrismaticJointDef prismaticDef = b3DefaultPrismaticJointDef();
        setBase(prismaticDef.base, bodyA, bodyB);
        prismaticDef.enableSpring = true;
        prismaticDef.hertz = 2.5f;
        prismaticDef.dampingRatio = 0.35f;
        prismaticDef.targetTranslation = 0.4f;
        prismaticDef.enableLimit = true;
        prismaticDef.lowerTranslation = -1.0f;
        prismaticDef.upperTranslation = 2.0f;
        prismaticDef.enableMotor = true;
        prismaticDef.maxMotorForce = 10.0f;
        prismaticDef.motorSpeed = -0.6f;
        b3JointId prismatic = b3CreatePrismaticJoint(world, prismaticDef);

        b3RevoluteJointDef revoluteDef = b3DefaultRevoluteJointDef();
        setBase(revoluteDef.base, bodyA, bodyB);
        revoluteDef.targetAngle = 0.1f;
        revoluteDef.enableSpring = true;
        revoluteDef.hertz = 3.25f;
        revoluteDef.dampingRatio = 0.55f;
        revoluteDef.enableLimit = true;
        revoluteDef.lowerAngle = -0.5f;
        revoluteDef.upperAngle = 0.75f;
        revoluteDef.enableMotor = true;
        revoluteDef.maxMotorTorque = 11.0f;
        revoluteDef.motorSpeed = 0.8f;
        b3JointId revolute = b3CreateRevoluteJoint(world, revoluteDef);

        b3SphericalJointDef sphericalDef = b3DefaultSphericalJointDef();
        setBase(sphericalDef.base, bodyA, bodyB);
        sphericalDef.enableSpring = true;
        sphericalDef.hertz = 2.75f;
        sphericalDef.dampingRatio = 0.65f;
        sphericalDef.targetRotation = b3Quat_identity.copy();
        sphericalDef.enableConeLimit = true;
        sphericalDef.coneAngle = 0.5f;
        sphericalDef.enableTwistLimit = true;
        sphericalDef.lowerTwistAngle = -0.4f;
        sphericalDef.upperTwistAngle = 0.6f;
        sphericalDef.enableMotor = true;
        sphericalDef.maxMotorTorque = 14.0f;
        sphericalDef.motorVelocity = new b3Vec3(0.2f, -0.3f, 0.4f);
        b3JointId spherical = b3CreateSphericalJoint(world, sphericalDef);

        b3WeldJointDef weldDef = b3DefaultWeldJointDef();
        setBase(weldDef.base, bodyA, bodyB);
        weldDef.linearHertz = 1.5f;
        weldDef.angularHertz = 2.5f;
        weldDef.linearDampingRatio = 0.2f;
        weldDef.angularDampingRatio = 0.3f;
        b3JointId weld = b3CreateWeldJoint(world, weldDef);

        b3WheelJointDef wheelDef = b3DefaultWheelJointDef();
        setBase(wheelDef.base, bodyA, bodyB);
        wheelDef.enableSuspensionSpring = true;
        wheelDef.suspensionHertz = 4.25f;
        wheelDef.suspensionDampingRatio = 0.7f;
        wheelDef.enableSuspensionLimit = true;
        wheelDef.lowerSuspensionLimit = -1.0f;
        wheelDef.upperSuspensionLimit = 2.0f;
        wheelDef.enableSpinMotor = true;
        wheelDef.maxSpinTorque = 15.0f;
        wheelDef.spinSpeed = 1.2f;
        wheelDef.enableSteering = true;
        wheelDef.steeringHertz = 3.75f;
        wheelDef.steeringDampingRatio = 0.5f;
        wheelDef.targetSteeringAngle = 0.25f;
        wheelDef.maxSteeringTorque = 16.0f;
        wheelDef.enableSteeringLimit = true;
        wheelDef.lowerSteeringLimit = -0.5f;
        wheelDef.upperSteeringLimit = 0.5f;
        b3JointId wheel = b3CreateWheelJoint(world, wheelDef);

        b3Joint_SetLocalFrameA(distance,
                new b3Transform(new b3Vec3(0.7f, -0.8f, 0.9f), b3Quat_identity));
        b3Joint_SetLocalFrameB(distance,
                new b3Transform(new b3Vec3(-1.0f, 1.1f, -1.2f), b3Quat_identity));
        b3Joint_SetCollideConnected(distance, true);
        b3Joint_WakeBodies(distance);
        b3Joint_SetConstraintTuning(distance, 7.0f, 0.35f);
        b3Joint_SetForceThreshold(distance, 8.0f);
        b3Joint_SetTorqueThreshold(distance, 9.0f);
        b3ParallelJoint_SetSpringHertz(parallel, 5.0f);
        b3ParallelJoint_SetSpringDampingRatio(parallel, 0.25f);
        b3ParallelJoint_SetMaxTorque(parallel, 17.0f);
        b3DistanceJoint_SetLength(distance, 2.5f);
        b3DistanceJoint_EnableSpring(distance, false);
        b3DistanceJoint_SetSpringForceRange(distance, -6.0f, 7.0f);
        b3DistanceJoint_SetSpringHertz(distance, 6.5f);
        b3DistanceJoint_SetSpringDampingRatio(distance, 0.75f);
        b3DistanceJoint_EnableLimit(distance, false);
        b3DistanceJoint_SetLengthRange(distance, 1.25f, 4.25f);
        b3DistanceJoint_EnableMotor(distance, false);
        b3DistanceJoint_SetMotorSpeed(distance, -1.5f);
        b3DistanceJoint_SetMaxMotorForce(distance, 18.0f);
        b3MotorJoint_SetLinearVelocity(motor, new b3Vec3(2.0f, -3.0f, 4.0f));
        b3MotorJoint_SetAngularVelocity(motor, new b3Vec3(0.3f, -0.4f, 0.5f));
        b3MotorJoint_SetMaxVelocityForce(motor, 19.0f);
        b3MotorJoint_SetMaxVelocityTorque(motor, 20.0f);
        b3MotorJoint_SetLinearHertz(motor, 5.5f);
        b3MotorJoint_SetLinearDampingRatio(motor, 0.15f);
        b3MotorJoint_SetAngularHertz(motor, 6.5f);
        b3MotorJoint_SetAngularDampingRatio(motor, 0.25f);
        b3MotorJoint_SetMaxSpringForce(motor, 21.0f);
        b3MotorJoint_SetMaxSpringTorque(motor, 22.0f);
        b3PrismaticJoint_EnableSpring(prismatic, false);
        b3PrismaticJoint_SetSpringHertz(prismatic, 5.25f);
        b3PrismaticJoint_SetSpringDampingRatio(prismatic, 0.45f);
        b3PrismaticJoint_SetTargetTranslation(prismatic, 0.75f);
        b3PrismaticJoint_EnableLimit(prismatic, false);
        b3PrismaticJoint_SetLimits(prismatic, -2.0f, 3.0f);
        b3PrismaticJoint_EnableMotor(prismatic, false);
        b3PrismaticJoint_SetMotorSpeed(prismatic, 1.75f);
        b3PrismaticJoint_SetMaxMotorForce(prismatic, 23.0f);
        b3RevoluteJoint_EnableSpring(revolute, false);
        b3RevoluteJoint_SetSpringHertz(revolute, 4.75f);
        b3RevoluteJoint_SetSpringDampingRatio(revolute, 0.5f);
        b3RevoluteJoint_SetTargetAngle(revolute, -0.2f);
        b3RevoluteJoint_EnableLimit(revolute, false);
        b3RevoluteJoint_SetLimits(revolute, -0.75f, 0.9f);
        b3RevoluteJoint_EnableMotor(revolute, false);
        b3RevoluteJoint_SetMotorSpeed(revolute, -1.25f);
        b3RevoluteJoint_SetMaxMotorTorque(revolute, 24.0f);
        b3SphericalJoint_EnableConeLimit(spherical, false);
        b3SphericalJoint_SetConeLimit(spherical, 0.65f);
        b3SphericalJoint_EnableTwistLimit(spherical, false);
        b3SphericalJoint_SetTwistLimits(spherical, -0.6f, 0.7f);
        b3SphericalJoint_EnableSpring(spherical, false);
        b3SphericalJoint_SetSpringHertz(spherical, 5.75f);
        b3SphericalJoint_SetSpringDampingRatio(spherical, 0.55f);
        b3SphericalJoint_SetTargetRotation(spherical, b3Quat_identity);
        b3SphericalJoint_EnableMotor(spherical, false);
        b3SphericalJoint_SetMotorVelocity(spherical, new b3Vec3(-0.2f, 0.4f, -0.6f));
        b3SphericalJoint_SetMaxMotorTorque(spherical, 25.0f);
        b3WeldJoint_SetLinearHertz(weld, 6.0f);
        b3WeldJoint_SetLinearDampingRatio(weld, 0.6f);
        b3WeldJoint_SetAngularHertz(weld, 7.0f);
        b3WeldJoint_SetAngularDampingRatio(weld, 0.7f);
        b3WheelJoint_EnableSuspension(wheel, false);
        b3WheelJoint_SetSuspensionHertz(wheel, 5.5f);
        b3WheelJoint_SetSuspensionDampingRatio(wheel, 0.65f);
        b3WheelJoint_EnableSuspensionLimit(wheel, false);
        b3WheelJoint_SetSuspensionLimits(wheel, -2.5f, 3.5f);
        b3WheelJoint_EnableSpinMotor(wheel, false);
        b3WheelJoint_SetSpinMotorSpeed(wheel, -2.0f);
        b3WheelJoint_SetMaxSpinTorque(wheel, 26.0f);
        b3WheelJoint_EnableSteering(wheel, false);
        b3WheelJoint_SetSteeringHertz(wheel, 4.5f);
        b3WheelJoint_SetSteeringDampingRatio(wheel, 0.35f);
        b3WheelJoint_SetMaxSteeringTorque(wheel, 27.0f);
        b3WheelJoint_EnableSteeringLimit(wheel, false);
        b3WheelJoint_SetSteeringLimits(wheel, -0.7f, 0.8f);
        b3WheelJoint_SetTargetSteeringAngle(wheel, -0.3f);
        b3DestroyJoint(filter, true);
        return distance;
    }

    private static float springForce(b3JointId joint, boolean lower) {
        float[] lowerForce = new float[1];
        float[] upperForce = new float[1];
        b3DistanceJoint_GetSpringForceRange(joint, lowerForce, upperForce);
        return lower ? lowerForce[0] : upperForce[0];
    }

    private static void setBase(b3JointDef base, b3BodyId bodyA, b3BodyId bodyB) {
        base.bodyIdA = bodyA;
        base.bodyIdB = bodyB;
        base.localFrameA = new b3Transform(new b3Vec3(0.1f, -0.2f, 0.3f), b3Quat_identity);
        base.localFrameB = new b3Transform(new b3Vec3(-0.4f, 0.5f, -0.6f), b3Quat_identity);
        base.forceThreshold = 12.0f;
        base.torqueThreshold = 13.0f;
        base.constraintHertz = 4.0f;
        base.constraintDampingRatio = 0.45f;
        base.drawScale = 1.25f;
        base.collideConnected = false;
    }

    private static void assertTransform(b3Transform expected, b3Transform actual) {
        assertEquals(expected.p.x, actual.p.x);
        assertEquals(expected.p.y, actual.p.y);
        assertEquals(expected.p.z, actual.p.z);
        assertEquals(expected.q.v.x, actual.q.v.x);
        assertEquals(expected.q.v.y, actual.q.v.y);
        assertEquals(expected.q.v.z, actual.q.v.z);
        assertEquals(expected.q.s, actual.q.s);
    }

    private static void compile(Path root, Path executable) throws Exception {
        NativeProbe.compile(root, "box3d_joint_lifecycle_recording_probe.c", executable);
    }
}
