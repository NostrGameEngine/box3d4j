package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyJoint;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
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
 * Pins the deferred dirty-island split across the native snapshot/replay format.
 */
final class SleepSplitRecordingParityTest {
    @Test
    void pendingSplitIslandSnapshotAndNextStepMatchNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_sleep_split_recording_probe");
        Path nativeFile = output.resolve("sleep-split-native.b3r");
        Path javaFile = output.resolve("sleep-split-java.b3r");
        Files.createDirectories(output);
        compile(root, executable);

        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        Process process = new ProcessBuilder(executable.toString(), nativeFile.toString(),
                Integer.toString(world.index1), Integer.toString(world.generation))
                .directory(root.toFile()).redirectErrorStream(true).start();
        String summary = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), summary);

        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.25f);
            b3BodyId[] bodies = new b3BodyId[3];
            for (int i = 0; i < bodies.length; ++i) {
                bodyDef.position = new b3Pos(2.0f * i, 0.0f, 0.0f);
                bodies[i] = b3CreateBody(world, bodyDef);
                b3CreateSphereShape(bodies[i], shapeDef, sphere);
            }
            int rootCreate = B3WorldPort.getBroadPhaseTreeRootForTest(world, b3_dynamicBody);

            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.length = 2.0f;
            jointDef.base.bodyIdA = bodies[0];
            jointDef.base.bodyIdB = bodies[1];
            b3CreateDistanceJoint(world, jointDef);
            jointDef.base.bodyIdA = bodies[1];
            jointDef.base.bodyIdB = bodies[2];
            b3JointId removed = b3CreateDistanceJoint(world, jointDef);
            b3DestroyJoint(removed, true);
            int rootDestroy = B3WorldPort.getBroadPhaseTreeRootForTest(world, b3_dynamicBody);

            // Reuse the freed slot with a static-static joint so this probe stays focused on the
            // pending island split without introducing another awake graph constraint.
            b3BodyDef staticDef = b3DefaultBodyDef();
            staticDef.position = new b3Pos(10.0f, 0.0f, 0.0f);
            b3BodyId spareA = b3CreateBody(world, staticDef);
            staticDef.position = new b3Pos(12.0f, 0.0f, 0.0f);
            b3BodyId spareB = b3CreateBody(world, staticDef);
            jointDef.base.bodyIdA = spareA;
            jointDef.base.bodyIdB = spareB;
            b3CreateDistanceJoint(world, jointDef);

            int rootStep1 = -1;
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 1);
                if (i == 0) {
                    rootStep1 = B3WorldPort.getBroadPhaseTreeRootForTest(world, b3_dynamicBody);
                }
            }
            int rootStep30 = B3WorldPort.getBroadPhaseTreeRootForTest(world, b3_dynamicBody);
            assertEquals(3, b3World_GetAwakeBodyCount(world));
            b3World_StartRecording(world, recording);
            b3World_Step(world, 1.0f / 60.0f, 1);
            int rootStep31 = B3WorldPort.getBroadPhaseTreeRootForTest(world, b3_dynamicBody);
            b3World_StopRecording(world);
            assertEquals(0, b3World_GetAwakeBodyCount(world));
            assertEquals(String.format("roots %d %d %d %d %d", rootCreate, rootDestroy,
                    rootStep1, rootStep30, rootStep31), summary.lines().findFirst().orElse(""));

            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            assertTrue(b3SaveRecordingToFile(recording, javaFile.toString()));
            assertEquals(nativeBytes.length, javaBytes.length);
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1));
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 4));
            assertArrayEquals(nativeBytes, javaBytes);

            process = new ProcessBuilder(executable.toString(), "validate", javaFile.toString())
                    .directory(root.toFile()).redirectErrorStream(true).start();
            String validation = new String(process.getInputStream().readAllBytes(),
                    StandardCharsets.UTF_8).trim();
            assertEquals(0, process.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    private static void compile(Path root, Path executable) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2",
                "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_sleep_split_recording_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
    }
}
