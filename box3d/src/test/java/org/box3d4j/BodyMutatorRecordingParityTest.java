package org.box3d4j;

import static org.box3d4j.B3.b3Body_ApplyAngularImpulse;
import static org.box3d4j.B3.b3Body_ApplyForce;
import static org.box3d4j.B3.b3Body_ApplyForceToCenter;
import static org.box3d4j.B3.b3Body_ApplyLinearImpulse;
import static org.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.box3d4j.B3.b3Body_ApplyTorque;
import static org.box3d4j.B3.b3Body_Disable;
import static org.box3d4j.B3.b3Body_Enable;
import static org.box3d4j.B3.b3Body_EnableContactRecycling;
import static org.box3d4j.B3.b3Body_EnableHitEvents;
import static org.box3d4j.B3.b3Body_EnableSleep;
import static org.box3d4j.B3.b3Body_SetAngularDamping;
import static org.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3Body_SetBullet;
import static org.box3d4j.B3.b3Body_SetGravityScale;
import static org.box3d4j.B3.b3Body_SetLinearDamping;
import static org.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.box3d4j.B3.b3Body_SetMassData;
import static org.box3d4j.B3.b3Body_SetMotionLocks;
import static org.box3d4j.B3.b3Body_SetName;
import static org.box3d4j.B3.b3Body_SetSleepThreshold;
import static org.box3d4j.B3.b3Body_SetTargetTransform;
import static org.box3d4j.B3.b3Body_SetTransform;
import static org.box3d4j.B3.b3Body_SetType;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyBody;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_kinematicBody;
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

final class BodyMutatorRecordingParityTest {
    @Test
    void supportedBodyMutationJournalMatchesNativeAndReplaysBothWays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path nativeFile = output.resolve("body-mutator-native.b3r");
        Path javaFile = output.resolve("body-mutator-java.b3r");
        Path executable = output.resolve("box3d_body_mutator_recording_probe");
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
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
        b3BodyId sacrificial = b3CreateBody(world, bodyDef);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(world, recording);
            mutateBody(body, sacrificial);
            b3World_Step(world, 0.0f, 1);
            b3World_StopRecording(world);

            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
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

    private static void mutateBody(b3BodyId body, b3BodyId sacrificial) {
        b3Body_SetAwake(body, false);
        b3Body_SetAwake(body, true);
        b3Body_SetTransform(body, new b3Pos(1.0f, 2.0f, 3.0f), b3Quat_identity);
        b3Body_SetType(body, b3_kinematicBody);
        b3Body_SetType(body, b3_dynamicBody);
        b3Body_SetName(body, "journal-body");
        b3Body_EnableSleep(body, false);
        b3Body_EnableSleep(body, true);
        b3Body_SetSleepThreshold(body, 0.125f);
        b3Body_Disable(body);
        b3Body_Enable(body);

        b3MotionLocks locks = new b3MotionLocks();
        locks.linearZ = true;
        locks.angularY = true;
        b3Body_SetMotionLocks(body, locks);
        b3Body_SetLinearVelocity(body, new b3Vec3(2.0f, -1.0f, 0.5f));
        b3Body_SetAngularVelocity(body, new b3Vec3(0.25f, -0.5f, 0.75f));
        b3Body_SetBullet(body, true);
        b3Body_EnableContactRecycling(body, false);
        b3Body_EnableHitEvents(body, true);

        b3MassData massData = new b3MassData();
        massData.mass = 2.0f;
        massData.center = new b3Vec3(0.1f, -0.2f, 0.3f);
        massData.inertia = new b3Matrix3(new b3Vec3(3.0f, 0.0f, 0.0f),
                new b3Vec3(0.0f, 4.0f, 0.0f), new b3Vec3(0.0f, 0.0f, 5.0f));
        b3Body_SetMassData(body, massData);
        b3Body_ApplyMassFromShapes(body);
        b3Body_SetLinearDamping(body, 0.2f);
        b3Body_SetAngularDamping(body, 0.3f);
        b3Body_SetGravityScale(body, -0.75f);

        b3Body_ApplyForce(body, new b3Vec3(1.0f, 2.0f, -3.0f),
                new b3Pos(1.5f, 2.25f, 2.75f), true);
        b3Body_ApplyForceToCenter(body, new b3Vec3(-0.5f, 0.75f, 1.25f), true);
        b3Body_ApplyTorque(body, new b3Vec3(0.4f, -0.6f, 0.8f), true);
        b3Body_ApplyLinearImpulse(body, new b3Vec3(0.2f, 0.3f, -0.4f),
                new b3Pos(1.25f, 2.5f, 3.0f), true);
        b3Body_ApplyLinearImpulseToCenter(body, new b3Vec3(-0.1f, 0.15f, 0.25f), true);
        b3Body_ApplyAngularImpulse(body, new b3Vec3(0.05f, -0.075f, 0.1f), true);
        b3WorldTransform target = new b3WorldTransform(new b3Pos(2.0f, 4.0f, 6.0f),
                new b3Quat(new b3Vec3(0.0f, 0.0f, 0.6f), 0.8f));
        b3Body_SetTargetTransform(body, target, 1.0f / 60.0f, true);
        b3DestroyBody(sacrificial);
    }

    private static void compile(Path root, Path executable) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2",
                "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_body_mutator_recording_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
    }
}
