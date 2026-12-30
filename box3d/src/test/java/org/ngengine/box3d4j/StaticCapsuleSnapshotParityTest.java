package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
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

final class StaticCapsuleSnapshotParityTest {
    @Test
    void staticCapsuleSnapshotMatchesNativeByteForByte() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("static-capsule.snapshot");
        Path exe = out.resolve("box3d_static_capsule_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), nativeFile.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(-1, 2, 4);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 625;
            shapeDef.baseMaterial.friction = .45f;
            shapeDef.enableContactEvents = true;
            b3CreateCapsuleShape(body, shapeDef,
                    new b3Capsule(new b3Vec3(-.5f, .25f, 1), new b3Vec3(1.5f, -.75f, 2), .6f));
            byte[] javaBytes = B3WorldPort.getBodyOnlySnapshotForTest(world);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
            b3Recording recording = b3CreateRecording(64);
            try {
                b3World_StartRecording(world, recording);
                b3World_Step(world, 1f / 60f, 2);
                b3World_StopRecording(world);
                byte[] bytes = b3Recording_GetData(recording);
                assertTrue(b3ValidateReplay(bytes, bytes.length, 1));
            } finally {
                b3DestroyRecording(recording);
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void compile(Path root, Path exe) throws Exception {
        NativeProbe.compile(root, "box3d_static_capsule_snapshot_probe.c", exe);
    }
}
