package org.box3d4j;

import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_EnableContinuous;
import static org.box3d4j.B3.b3World_EnableSleeping;
import static org.box3d4j.B3.b3World_EnableWarmStarting;
import static org.box3d4j.B3.b3World_SetContactRecycleDistance;
import static org.box3d4j.B3.b3World_SetContactTuning;
import static org.box3d4j.B3.b3World_SetGravity;
import static org.box3d4j.B3.b3World_SetHitEventThreshold;
import static org.box3d4j.B3.b3World_SetMaximumLinearSpeed;
import static org.box3d4j.B3.b3World_SetRestitutionThreshold;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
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

final class WorldConfigRecordingParityTest {
    @Test
    void worldConfigurationJournalMatchesNativeAndReplaysBothWays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path nativeFile = output.resolve("world-config-native.b3r");
        Path javaFile = output.resolve("world-config-java.b3r");
        Path executable = output.resolve("box3d_world_config_recording_probe");
        Files.createDirectories(output);
        compile(root, executable);

        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        Process process = new ProcessBuilder(executable.toString(), nativeFile.toString(),
                Integer.toString(world.index1), Integer.toString(world.generation))
                .directory(root.toFile()).redirectErrorStream(true).start();
        String generated = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), generated);

        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(world, recording);
            b3World_EnableSleeping(world, false);
            b3World_EnableContinuous(world, false);
            b3World_SetRestitutionThreshold(world, 0.75f);
            b3World_SetHitEventThreshold(world, 0.5f);
            b3World_SetGravity(world, new b3Vec3(1.0f, -2.0f, 3.0f));
            b3World_SetContactTuning(world, 22.0f, 0.6f, 3.0f);
            b3World_SetContactRecycleDistance(world, 0.125f);
            b3World_SetMaximumLinearSpeed(world, 321.0f);
            b3World_EnableWarmStarting(world, false);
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

    private static void compile(Path root, Path executable) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2",
                "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_world_config_recording_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
    }
}
