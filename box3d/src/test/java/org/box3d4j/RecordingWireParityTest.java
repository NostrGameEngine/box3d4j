package org.box3d4j;

import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class RecordingWireParityTest {
    @Test
    void framedPrimitiveRecordsMatchNativeBytes() throws Exception {
        b3Recording recording = b3CreateRecording(1);
        b3WorldId world = new b3WorldId(7, 11);
        B3RecordingPort.recordStepForTest(recording, world, 1f / 60f, 4);
        B3RecordingPort.recordStateHashForTest(recording, world, 0xFEDCBA9876543210L);
        B3RecordingPort.recordDestroyWorldForTest(recording, world);
        B3RecordingPort.recordBoundsForTest(recording,
                new b3AABB(new b3Vec3(-1, -2, -3), new b3Vec3(4, 5, 6)));
        byte[] data = b3Recording_GetData(recording);
        StringBuilder hex = new StringBuilder();
        for (byte b : data) {
            hex.append(String.format("%02x", b & 255));
        }
        assertEquals(runProbe(), data.length + "\n" + hex);
        b3DestroyRecording(recording);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path exe = out.resolve("box3d_record_wire_probe");
        Files.createDirectories(out);
        List<String> cmd = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(cmd::add);
        }
        cmd.add(root.resolve("tools/parity/box3d_record_wire_probe.c").toString());
        cmd.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process p = new ProcessBuilder(cmd).directory(root.toFile()).redirectErrorStream(true).start();
        String text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), text);
        p = new ProcessBuilder(exe.toString()).directory(root.toFile()).redirectErrorStream(true).start();
        text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), text);
        return text;
    }
}
