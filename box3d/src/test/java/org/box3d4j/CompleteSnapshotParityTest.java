package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DestroyBody;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3ValidateReplay;
import static org.box3d4j.B3.b3World_StartRecording;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3World_StopRecording;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;

final class CompleteSnapshotParityTest {
    @Test
    void capturedNativeLifecycleStatesContinueInNativeC() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity/complete-snapshots");
        Path exe = out.resolve("snapshot-probe");
        Files.createDirectories(out);
        compile(root, exe);
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("snapshots-complete-f36d061.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(input)) {
            fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        int count = fixture.getInt();
        assertEquals(219, count);
        List<Executable> checks = new ArrayList<>();
        for (int scene = 0; scene < count; scene++) {
            assertEquals(scene, fixture.getInt());
            byte[] bytes = new byte[fixture.getInt()];
            fixture.get(bytes);
            int index = scene;
            checks.add(() -> verify(bytes, index, out, exe));
        }
        assertFalse(fixture.hasRemaining());
        assertAll(checks);
    }

    private void verify(byte[] bytes, int scene, Path out, Path exe) throws Exception {
        B3RecordingPort.ReplaySession session = B3RecordingPort.createReplaySession(bytes, bytes.length, 1,
                null, null, null);
        assertNotNull(session, "seed scene=" + scene);
        b3Recording recording = b3CreateRecording(64);
        try {
            b3World_StartRecording(session.worldId, recording);
            b3BodyId temporary = null;
            for (int frame = 0; frame < 12; frame++) {
                if (frame == 4 || frame == 8) {
                    b3BodyDef def = b3DefaultBodyDef();
                    def.type = b3_dynamicBody;
                    def.position = new b3Pos(100 + frame, 10, 0);
                    def.linearVelocity = new b3Vec3(.125f, -.25f, .5f);
                    temporary = b3CreateBody(session.worldId, def);
                    b3CreateSphereShape(temporary, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
                }
                if (frame == 6 || frame == 10) {
                    b3DestroyBody(temporary);
                    temporary = null;
                }
                b3World_Step(session.worldId, 1f / 60, 4);
            }
            b3World_StopRecording(session.worldId);
            byte[] captured = b3Recording_GetData(recording);
            assertTrue(b3ValidateReplay(captured, captured.length, 1), "Java continuation scene=" + scene);
            Path file = out.resolve("scene-" + scene + ".b3rec");
            Files.write(file, captured);
            Process process = new ProcessBuilder(exe.toString(), "validate", file.toString())
                    .redirectErrorStream(true).start();
            String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
            assertEquals(0, process.waitFor(), "native continuation scene=" + scene + " " + output);
        } finally {
            b3DestroyRecording(recording);
            B3RecordingPort.destroyReplaySession(session);
        }
    }

    private static void compile(Path root, Path exe) throws Exception {
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_complete_snapshot_fixture_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process process = new ProcessBuilder(command).redirectErrorStream(true).start();
        String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), output);
    }
}
