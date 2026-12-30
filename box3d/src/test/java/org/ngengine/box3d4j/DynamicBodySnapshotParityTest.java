package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

final class DynamicBodySnapshotParityTest {
    @Test
    void awakeDynamicBodySnapshotMatchesNativeByteForByte() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path nativeFile = out.resolve("dynamic-body.snapshot");
        Path exe = out.resolve("box3d_dynamic_body_snapshot_probe");
        Files.createDirectories(out);
        compile(root, exe);
        Process p = new ProcessBuilder(exe.toString(), nativeFile.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        String summary = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), summary);
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(-4, 5.5f, 6.25f);
            bodyDef.linearVelocity = new b3Vec3(1, -2, 3);
            bodyDef.angularVelocity = new b3Vec3(.25f, .5f, -.75f);
            bodyDef.linearDamping = .2f;
            bodyDef.angularDamping = .3f;
            bodyDef.gravityScale = .75f;
            bodyDef.sleepThreshold = .1f;
            bodyDef.name = "dynamic-snapshot";
            bodyDef.fixedRotation = true;
            bodyDef.isBullet = true;
            b3CreateBody(world, bodyDef);
            byte[] javaBytes = B3WorldPort.getBodyOnlySnapshotForTest(world);
            byte[] nativeBytes = Files.readAllBytes(nativeFile);
            assertEquals(nativeBytes.length, javaBytes.length);
            assertArrayEquals(nativeBytes, javaBytes);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void compile(Path root, Path exe) throws Exception {
        NativeProbe.compile(root, "box3d_dynamic_body_snapshot_probe.c", exe);
    }
}
