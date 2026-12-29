package org.box3d4j;

import static org.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class EmptySeedRecordingParityTest {
    @Test
    void emptySeedCreateMutateAndStepRecordingIsNativeCompatible() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("empty-seed-native.b3r");
        Path exe = out.resolve("box3d_empty_seed_recording_probe");
        Files.createDirectories(out);
        compile(root, exe);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        Process p = new ProcessBuilder(exe.toString(), nativeFile.toString(), Integer.toString(world.index1),
                Integer.toString(world.generation)).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(world, recording);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(1, 2, 3);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
            b3Body_SetLinearVelocity(body, new b3Vec3(2, 0, 0));
            b3World_Step(world, 1f / 60f, 2);
            b3World_StopRecording(world);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1), "native bytes");
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 1), "java bytes");
            byte[] corrupt = javaBytes.clone();
            int headerEnd = 48 + (int) u64(corrupt, 24);
            corrupt[headerEnd + 8] ^= 1;
            assertFalse(b3ValidateReplay(corrupt, corrupt.length, 1));
            Path javaFile = out.resolve("empty-seed-java.b3r");
            assertTrue(b3SaveRecordingToFile(recording, javaFile.toString()));
            p = new ProcessBuilder(exe.toString(), "validate", javaFile.toString()).directory(root.toFile())
                    .redirectErrorStream(true).start();
            String validation = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
            assertEquals(0, p.waitFor(), validation);
            assertEquals("1", validation);
        } finally {
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    private static void compile(Path root, Path exe) throws Exception {
        List<String> cmd = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(cmd::add);
        }
        cmd.add(root.resolve("tools/parity/box3d_empty_seed_recording_probe.c").toString());
        cmd.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process p = new ProcessBuilder(cmd).directory(root.toFile()).redirectErrorStream(true).start();
        String text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), text);
    }

    private static long u64(byte[] data, int offset) {
        long value = 0;
        for (int i = 0; i < 8; ++i) {
            value |= (long) (data[offset + i] & 255) << (8 * i);
        }
        return value;
    }
}
