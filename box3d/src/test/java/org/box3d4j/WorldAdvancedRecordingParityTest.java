package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultExplosionDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_EnableSpeculative;
import static org.box3d4j.B3.b3World_Explode;
import static org.box3d4j.B3.b3World_RebuildStaticTree;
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

final class WorldAdvancedRecordingParityTest {
    @Test
    void explosionStaticTreeRebuildAndSpeculativeToggleMatchNativeAndReplayBothWays() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path nativeFile = output.resolve("world-advanced-native.b3r");
        Path javaFile = output.resolve("world-advanced-java.b3r");
        Path executable = output.resolve("box3d_world_advanced_recording_probe");
        Files.createDirectories(output);
        compile(root, executable);

        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        Process process = new ProcessBuilder(executable.toString(), nativeFile.toString(),
                Integer.toString(world.index1), Integer.toString(world.generation))
                .directory(root.toFile()).redirectErrorStream(true).start();
        String generated = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), generated);

        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(-4.0f, 1.0f, 0.5f);
            b3BodyId ground = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.filter.categoryBits = 0x2L;
            b3CreateSphereShape(ground, shapeDef, new b3Sphere(new b3Vec3(), 0.75f));

            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(2.0f, 0.5f, -0.25f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef = b3DefaultShapeDef();
            shapeDef.density = 2.0f;
            shapeDef.filter.categoryBits = 0x4L;
            shapeDef.explosionScale = 1.25f;
            b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(0.25f, -0.5f, 0.75f), 0.8f));

            b3World_StartRecording(world, recording);
            b3ExplosionDef explosion = b3DefaultExplosionDef();
            explosion.maskBits = 0x4L;
            explosion.position = new b3Pos();
            explosion.radius = 0.25f;
            explosion.falloff = 4.0f;
            explosion.impulsePerArea = 7.5f;
            b3World_Explode(world, explosion);
            b3World_RebuildStaticTree(world);
            b3World_EnableSpeculative(world, false);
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
        command.add(root.resolve("tools/parity/box3d_world_advanced_recording_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
    }
}
