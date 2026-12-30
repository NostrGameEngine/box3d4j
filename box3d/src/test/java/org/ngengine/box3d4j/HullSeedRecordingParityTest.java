package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

final class HullSeedRecordingParityTest {
    @Test
    void javaHullSeedRecordingPassesNativeReplay() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("hull-seed-native.b3r");
        Path javaFile = out.resolve("hull-seed-java.b3r");
        Path exe = out.resolve("box3d_hull_seed_recording_probe");
        Files.createDirectories(out);
        compile(root, exe);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        Process p = new ProcessBuilder(exe.toString(), nativeFile.toString(), Integer.toString(world.index1),
                Integer.toString(world.generation)).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String generated = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), generated);
        byte[] nativeBytes = Files.readAllBytes(nativeFile);
        assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1), "native bytes");
        b3Recording recording = b3CreateRecording(64);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(1, 2, 3);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = .4f;
            b3CreateHullShape(body, shapeDef, b3MakeBoxHull(.5f, .75f, 1).base);
            b3World_StartRecording(world, recording);
            b3World_Step(world, 1f / 60f, 2);
            b3World_StopRecording(world);
            byte[] javaBytes = b3Recording_GetData(recording);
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
        NativeProbe.compile(root, "box3d_hull_seed_recording_probe.c", exe);
    }
}
