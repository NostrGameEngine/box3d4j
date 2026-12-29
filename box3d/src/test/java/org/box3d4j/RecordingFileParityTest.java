package org.box3d4j;

import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3GetByteCount;
import static org.box3d4j.B3.b3LoadRecordingFromFile;
import static org.box3d4j.B3.b3Recording_GetData;
import static org.box3d4j.B3.b3Recording_GetSize;
import static org.box3d4j.B3.b3SaveRecordingToFile;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;

final class RecordingFileParityTest {
    @Test
    void nativeRecordingLoadsAndSavesWithoutChangingAnyByte() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = compileProbe(root, output);
        Path nativeFile = output.resolve("native-recording.b3r");
        Path javaFile = output.resolve("java-recording.b3r");
        run(executable, root, "write", nativeFile.toString());

        b3Recording recording = b3LoadRecordingFromFile(nativeFile.toString());
        assertNotNull(recording);
        byte[] nativeBytes = Files.readAllBytes(nativeFile);
        assertEquals(nativeBytes.length, b3Recording_GetSize(recording));
        assertArrayEquals(nativeBytes, b3Recording_GetData(recording));
        assertEquals(0x42, nativeBytes[0] & 0xff);
        assertEquals(0x33, nativeBytes[1] & 0xff);
        assertEquals(6, nativeBytes[4] & 0xff);
        assertEquals(9, nativeBytes[6] & 0xff);
        assertTrue(b3SaveRecordingToFile(recording, javaFile.toString()));
        assertArrayEquals(nativeBytes, Files.readAllBytes(javaFile));
        assertEquals(run(executable, root, "read", nativeFile.toString()),
                run(executable, root, "read", javaFile.toString()));
        b3DestroyRecording(recording);
    }

    @Test
    void lifecycleAndInvalidFileBehaviorFollowTheNativeContract() throws Exception {
        long baseline = b3GetByteCount();
        b3Recording recording = b3CreateRecording(7);
        assertEquals(baseline + 7, b3GetByteCount());
        assertEquals(0, b3Recording_GetSize(recording));
        assertArrayEquals(new byte[0], b3Recording_GetData(recording));
        b3DestroyRecording(recording);
        assertEquals(baseline, b3GetByteCount());
        b3DestroyRecording(recording);
        b3DestroyRecording(null);

        Path invalid = Files.createTempFile("box3d4j-invalid-recording", ".b3r");
        Files.write(invalid, new byte[48]);
        assertNull(b3LoadRecordingFromFile(invalid.toString()));
        assertNull(b3LoadRecordingFromFile(null));
        assertFalse(b3SaveRecordingToFile(null, invalid.toString()));
    }

    private static Path compileProbe(Path root, Path output) throws Exception {
        Files.createDirectories(output);
        Path executable = output.resolve("box3d_recording_file_probe");
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_recording_file_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
        return executable;
    }

    private static String run(Path executable, Path root, String... args) throws Exception {
        List<String> command = new ArrayList<>();
        command.add(executable.toString());
        command.addAll(Arrays.asList(args));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return text;
    }
}
