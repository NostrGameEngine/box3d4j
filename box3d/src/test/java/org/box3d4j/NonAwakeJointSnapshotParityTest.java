package org.box3d4j;

import static org.box3d4j.B3.b3Body_Disable;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateFilterJoint;
import static org.box3d4j.B3.b3CreateMotorJoint;
import static org.box3d4j.B3.b3CreateParallelJoint;
import static org.box3d4j.B3.b3CreatePrismaticJoint;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateRevoluteJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateSphericalJoint;
import static org.box3d4j.B3.b3CreateWeldJoint;
import static org.box3d4j.B3.b3CreateWheelJoint;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultFilterJointDef;
import static org.box3d4j.B3.b3DefaultMotorJointDef;
import static org.box3d4j.B3.b3DefaultParallelJointDef;
import static org.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.box3d4j.B3.b3DefaultWeldJointDef;
import static org.box3d4j.B3.b3DefaultWheelJointDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3Vec3_axisZ;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_distanceJoint;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_filterJoint;
import static org.box3d4j.B3.b3_motorJoint;
import static org.box3d4j.B3.b3_parallelJoint;
import static org.box3d4j.B3.b3_prismaticJoint;
import static org.box3d4j.B3.b3_revoluteJoint;
import static org.box3d4j.B3.b3_sphericalJoint;
import static org.box3d4j.B3.b3_weldJoint;
import static org.box3d4j.B3.b3_wheelJoint;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Exact snapshot/replay coverage for every joint union outside the awake constraint graph.
 */
final class NonAwakeJointSnapshotParityTest {
    @Test
    void sleepingAndDisabledJointFamiliesMatchNativeSnapshotsAndRecordings() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_non_awake_joint_snapshot_probe");
        Files.createDirectories(output);
        compileProbe(root, executable);
        verifyMode(root, output, executable, "sleeping-revolute");
        verifyMode(root, output, executable, "disabled-wheel");
        verifyMode(root, output, executable, "sleeping-all");
        verifyMode(root, output, executable, "disabled-all");
    }

    private static void verifyMode(Path root, Path output, Path executable, String mode) throws Exception {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording recording = b3CreateRecording(64);
        Path nativeSnapshot = output.resolve(mode + ".snapshot");
        Path nativeRecording = output.resolve(mode + "-native.b3r");
        Path javaRecording = output.resolve(mode + "-java.b3r");
        try {
            buildScene(world, mode);
            Process process = new ProcessBuilder(executable.toString(), mode,
                    nativeSnapshot.toString(), nativeRecording.toString(),
                    Integer.toString(world.index1), Integer.toString(world.generation))
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String outputText = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8)
                    .trim();
            assertEquals(0, process.waitFor(), outputText);

            B3RecordingPort.prepareCapture(recording);
            byte[] javaSnapshot = B3WorldPort.getRecordingSnapshotForTest(world, recording);
            assertArrayEquals(Files.readAllBytes(nativeSnapshot), javaSnapshot, mode + " snapshot");

            b3World_StartRecording(world, recording);
            b3World_StopRecording(world);
            byte[] javaBytes = b3Recording_GetData(recording);
            byte[] nativeBytes = Files.readAllBytes(nativeRecording);
            assertArrayEquals(nativeBytes, javaBytes, mode + " recording");
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1), mode + " native replay in Java");
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 1), mode + " Java replay in Java");
            assertTrue(b3SaveRecordingToFile(recording, javaRecording.toString()));

            process = new ProcessBuilder(executable.toString(), "validate", javaRecording.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8)
                    .trim();
            assertEquals(0, process.waitFor(), validation);
            assertEquals("1", validation, mode + " Java replay in native");
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    private static void buildScene(b3WorldId world, String mode) {
        if ("sleeping-all".equals(mode) || "disabled-all".equals(mode)) {
            buildAllJointScene(world, "disabled-all".equals(mode));
            return;
        }

        b3BodyId bodyA = b3CreateBody(world, b3DefaultBodyDef());
        b3BodyDef dynamicDef = b3DefaultBodyDef();
        dynamicDef.type = b3_dynamicBody;
        dynamicDef.position = new b3Pos(2.4f, 0.0f, 0.0f);
        b3BodyId bodyB = b3CreateBody(world, dynamicDef);
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.25f);
        b3CreateSphereShape(bodyA, b3DefaultShapeDef(), sphere);
        b3CreateSphereShape(bodyB, b3DefaultShapeDef(), sphere);

        if ("sleeping-revolute".equals(mode)) {
            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            configureBase(jointDef.base, bodyA, bodyB);
            jointDef.targetAngle = 0.15f;
            jointDef.enableSpring = true;
            jointDef.hertz = 3.5f;
            jointDef.dampingRatio = 0.45f;
            jointDef.enableLimit = true;
            jointDef.lowerAngle = -0.25f;
            jointDef.upperAngle = 0.35f;
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 9.5f;
            jointDef.motorSpeed = -0.6f;
            b3CreateRevoluteJoint(world, jointDef);
            b3World_Step(world, 0.0f, 1);
            b3Body_SetAwake(bodyB, false);
            return;
        }

        if ("disabled-wheel".equals(mode)) {
            b3WheelJointDef jointDef = b3DefaultWheelJointDef();
            configureBase(jointDef.base, bodyA, bodyB);
            jointDef.enableSuspensionSpring = true;
            jointDef.suspensionHertz = 3.5f;
            jointDef.suspensionDampingRatio = 0.45f;
            jointDef.enableSuspensionLimit = true;
            jointDef.lowerSuspensionLimit = -0.25f;
            jointDef.upperSuspensionLimit = 0.35f;
            jointDef.enableSpinMotor = true;
            jointDef.maxSpinTorque = 9.5f;
            jointDef.spinSpeed = -0.6f;
            jointDef.enableSteering = true;
            jointDef.steeringHertz = 4.25f;
            jointDef.steeringDampingRatio = 0.55f;
            jointDef.targetSteeringAngle = 0.15f;
            jointDef.maxSteeringTorque = 7.75f;
            jointDef.enableSteeringLimit = true;
            jointDef.lowerSteeringLimit = -0.2f;
            jointDef.upperSteeringLimit = 0.3f;
            b3CreateWheelJoint(world, jointDef);
            b3Body_Disable(bodyB);
            return;
        }

        throw new IllegalArgumentException(mode);
    }

    private static void buildAllJointScene(b3WorldId world, boolean disabled) {
        b3BodyId bodyA = b3CreateBody(world, b3DefaultBodyDef());
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.25f);
        b3CreateSphereShape(bodyA, b3DefaultShapeDef(), sphere);

        b3BodyId[] bodies = new b3BodyId[b3_wheelJoint + 1];
        for (int type = b3_parallelJoint; type <= b3_wheelJoint; ++type) {
            b3BodyDef dynamicDef = b3DefaultBodyDef();
            dynamicDef.type = b3_dynamicBody;
            dynamicDef.position = new b3Pos(2.4f + 3.0f * type, 0.25f * type, -0.1f * type);
            b3BodyId bodyB = b3CreateBody(world, dynamicDef);
            b3CreateSphereShape(bodyB, b3DefaultShapeDef(), sphere);
            createConfiguredJoint(world, type, bodyA, bodyB);
            bodies[type] = bodyB;
        }

        if (!disabled) {
            b3World_Step(world, 0.0f, 1);
        }
        for (b3BodyId body : bodies) {
            if (disabled) {
                b3Body_Disable(body);
            } else {
                b3Body_SetAwake(body, false);
            }
        }
    }

    private static void createConfiguredJoint(b3WorldId world, int type,
            b3BodyId bodyA, b3BodyId bodyB) {
        if (type == b3_parallelJoint) {
            b3ParallelJointDef def = b3DefaultParallelJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.hertz = 2.0f;
            def.dampingRatio = 0.4f;
            def.maxTorque = 3.0f;
            b3CreateParallelJoint(world, def);
        } else if (type == b3_distanceJoint) {
            b3DistanceJointDef def = b3DefaultDistanceJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.length = 2.0f;
            def.enableSpring = true;
            def.lowerSpringForce = -4.0f;
            def.upperSpringForce = 5.0f;
            def.hertz = 3.0f;
            def.dampingRatio = 0.6f;
            def.enableLimit = true;
            def.minLength = 1.0f;
            def.maxLength = 3.0f;
            def.enableMotor = true;
            def.maxMotorForce = 4.0f;
            def.motorSpeed = 0.2f;
            b3CreateDistanceJoint(world, def);
        } else if (type == b3_filterJoint) {
            b3FilterJointDef def = b3DefaultFilterJointDef();
            configureBase(def.base, bodyA, bodyB);
            b3CreateFilterJoint(world, def);
        } else if (type == b3_motorJoint) {
            b3MotorJointDef def = b3DefaultMotorJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.linearVelocity = new b3Vec3(1.0f, -2.0f, 3.0f);
            def.maxVelocityForce = 6.0f;
            def.angularVelocity = new b3Vec3(-0.25f, 0.5f, -0.75f);
            def.maxVelocityTorque = 7.0f;
            def.linearHertz = 3.5f;
            def.linearDampingRatio = 0.3f;
            def.maxSpringForce = 8.0f;
            def.angularHertz = 4.5f;
            def.angularDampingRatio = 0.4f;
            def.maxSpringTorque = 9.0f;
            b3CreateMotorJoint(world, def);
        } else if (type == b3_prismaticJoint) {
            b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.enableSpring = true;
            def.hertz = 2.5f;
            def.dampingRatio = 0.35f;
            def.targetTranslation = 0.4f;
            def.enableLimit = true;
            def.lowerTranslation = -1.0f;
            def.upperTranslation = 2.0f;
            def.enableMotor = true;
            def.maxMotorForce = 10.0f;
            def.motorSpeed = -0.6f;
            b3CreatePrismaticJoint(world, def);
        } else if (type == b3_revoluteJoint) {
            b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.targetAngle = 0.1f;
            def.enableSpring = true;
            def.hertz = 3.25f;
            def.dampingRatio = 0.55f;
            def.enableLimit = true;
            def.lowerAngle = -0.5f;
            def.upperAngle = 0.75f;
            def.enableMotor = true;
            def.maxMotorTorque = 11.0f;
            def.motorSpeed = 0.8f;
            b3CreateRevoluteJoint(world, def);
        } else if (type == b3_sphericalJoint) {
            b3SphericalJointDef def = b3DefaultSphericalJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.enableSpring = true;
            def.hertz = 2.75f;
            def.dampingRatio = 0.65f;
            def.targetRotation = b3Quat_identity.copy();
            def.enableConeLimit = true;
            def.coneAngle = 0.5f;
            def.enableTwistLimit = true;
            def.lowerTwistAngle = -0.4f;
            def.upperTwistAngle = 0.6f;
            def.enableMotor = true;
            def.maxMotorTorque = 14.0f;
            def.motorVelocity = new b3Vec3(0.2f, -0.3f, 0.4f);
            b3CreateSphericalJoint(world, def);
        } else if (type == b3_weldJoint) {
            b3WeldJointDef def = b3DefaultWeldJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.linearHertz = 1.5f;
            def.angularHertz = 2.5f;
            def.linearDampingRatio = 0.2f;
            def.angularDampingRatio = 0.3f;
            b3CreateWeldJoint(world, def);
        } else if (type == b3_wheelJoint) {
            b3WheelJointDef def = b3DefaultWheelJointDef();
            configureBase(def.base, bodyA, bodyB);
            def.enableSuspensionSpring = true;
            def.suspensionHertz = 4.25f;
            def.suspensionDampingRatio = 0.7f;
            def.enableSuspensionLimit = true;
            def.lowerSuspensionLimit = -1.0f;
            def.upperSuspensionLimit = 2.0f;
            def.enableSpinMotor = true;
            def.maxSpinTorque = 15.0f;
            def.spinSpeed = 1.2f;
            def.enableSteering = true;
            def.steeringHertz = 3.75f;
            def.steeringDampingRatio = 0.5f;
            def.targetSteeringAngle = 0.25f;
            def.maxSteeringTorque = 16.0f;
            def.enableSteeringLimit = true;
            def.lowerSteeringLimit = -0.5f;
            def.upperSteeringLimit = 0.5f;
            b3CreateWheelJoint(world, def);
        } else {
            throw new IllegalArgumentException("unknown joint type " + type);
        }
    }

    private static void configureBase(b3JointDef base, b3BodyId bodyA, b3BodyId bodyB) {
        base.bodyIdA = bodyA;
        base.bodyIdB = bodyB;
        base.localFrameA = new b3Transform(new b3Vec3(0.2f, -0.1f, 0.3f),
                b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.25f));
        base.localFrameB = new b3Transform(new b3Vec3(-0.4f, 0.5f, 0.25f),
                b3MakeQuatFromAxisAngle(b3Vec3_axisY, -0.35f));
        base.forceThreshold = 7.5f;
        base.torqueThreshold = 8.5f;
        base.constraintHertz = 12.5f;
        base.constraintDampingRatio = 0.65f;
        base.drawScale = 1.75f;
        base.collideConnected = true;
    }

    private static void compileProbe(Path root, Path executable) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList(
                "clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                "-I" + root.resolve("vendor/box3d/include"), "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_non_awake_joint_snapshot_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), output);
    }
}
