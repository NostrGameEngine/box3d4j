package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

final class PopulatedSeedRecordingParityTest {
    @Test
    void populatedStaticSphereSeedRecordingIsNativeCompatible() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("populated-seed-native.b3r");
        Path javaFile = out.resolve("populated-seed-java.b3r");
        Path exe = out.resolve("box3d_populated_seed_recording_probe");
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
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(2, 3, -4);
            bodyDef.name = "seed-body";
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = .35f;
            shapeDef.baseMaterial.restitution = .6f;
            shapeDef.filter.categoryBits = 0x12;
            shapeDef.filter.maskBits = 0x345;
            b3CreateSphereShape(body, shapeDef, new b3Sphere(new b3Vec3(.25f, -.5f, .75f), 1.25f));
            b3World_StartRecording(world, recording);
            b3World_Step(world, 1f / 60f, 2);
            b3World_StopRecording(world);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1), "native bytes");
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 1), "java bytes");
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
        NativeProbe.compile(root, "box3d_populated_seed_recording_probe.c", exe);
    }
}
