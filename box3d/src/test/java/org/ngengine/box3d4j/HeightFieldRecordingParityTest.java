package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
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

final class HeightFieldRecordingParityTest {
    @Test
    void createHeightFieldJournalRegistryAndReplayMatchNative() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("height-field-native.b3r");
        Path exe = out.resolve("box3d_height_field_recording_probe");
        Files.createDirectories(out);
        compile(root, exe);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        Process p = new ProcessBuilder(exe.toString(), nativeFile.toString(), Integer.toString(world.index1),
                Integer.toString(world.generation)).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3Recording recording = b3CreateRecording(64);
        b3HeightFieldData heightField = b3CreateGrid(4, 5, new b3Vec3(1.25f, .75f, 1.5f), true);
        try {
            b3World_StartRecording(world, recording);
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = .31f;
            b3CreateHeightFieldShape(body, shapeDef, heightField);
            b3World_Step(world, 1f / 60f, 2);
            b3World_StopRecording(world);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            byte[] javaBytes = b3Recording_GetData(recording);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            assertTrue(b3ValidateReplay(nativeBytes, nativeBytes.length, 1));
            assertTrue(b3ValidateReplay(javaBytes, javaBytes.length, 1));
        } finally {
            b3DestroyHeightField(heightField);
            b3DestroyRecording(recording);
            b3DestroyWorld(world);
        }
    }

    private static void compile(Path root, Path exe) throws Exception {
        NativeProbe.compile(root, "box3d_height_field_recording_probe.c", exe);
    }
}
