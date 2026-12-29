package org.box3d4j;

import static org.box3d4j.B3.b3ClipVector;
import static org.box3d4j.B3.b3SolvePlanes;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class MoverPlaneParityTest {
    @Test
    void solveAndClipMatchTheNativeFloatOracle() throws Exception {
        assertEquals(nativeOutput(), javaOutput());
    }

    private static String javaOutput() {
        List<String> lines = new ArrayList<>();
        add(lines, "empty", new b3Vec3(1.25f, -2.5f, 3.75f), new b3Vec3(-1.0f, 2.0f, -3.0f));
        add(lines, "corner", new b3Vec3(-1.0f, -2.0f, 0.25f), new b3Vec3(-3.0f, -4.0f, 2.0f),
                plane(1, 0, 0, 0, Float.MAX_VALUE, 9, true),
                plane(0, 1, 0, 0, Float.MAX_VALUE, 9, true));
        add(lines, "soft", new b3Vec3(0, 1, -1), new b3Vec3(-4, 2, -6),
                plane(1, 0, 0, .5f, .2f, 7, false),
                plane(0, 0, 1, -.25f, Float.MAX_VALUE, 7, true));
        add(lines, "slope", new b3Vec3(-.7f, -.4f, 1.5f), new b3Vec3(-2, -3, 4),
                plane(.6f, .8f, 0, .3f, Float.MAX_VALUE, -1, true),
                plane(0, 0, -1, -.1f, .75f, -1, true),
                plane(-1, 0, 0, -.2f, Float.MAX_VALUE, -1, false));
        return String.join("\n", lines);
    }

    private static b3CollisionPlane plane(float x, float y, float z, float offset,
            float limit, float push, boolean clip) {
        b3CollisionPlane result = new b3CollisionPlane(new b3Plane(new b3Vec3(x, y, z), offset), limit, clip);
        result.push = push;
        return result;
    }

    private static void add(List<String> lines, String name, b3Vec3 target, b3Vec3 vector,
            b3CollisionPlane... planes) {
        b3PlaneSolverResult result = b3SolvePlanes(target, planes, planes.length);
        b3Vec3 clipped = b3ClipVector(vector, planes, planes.length);
        StringBuilder line = new StringBuilder(String.format(Locale.ROOT,
                "%s %d %08x %08x %08x %08x %08x %08x",
                name, result.iterationCount, bits(result.delta.x), bits(result.delta.y), bits(result.delta.z),
                bits(clipped.x), bits(clipped.y), bits(clipped.z)));
        for (b3CollisionPlane plane : planes) {
            line.append(String.format(Locale.ROOT, " %08x", bits(plane.push)));
        }
        lines.add(line.toString());
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String nativeOutput() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_mover_plane_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_mover_plane_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String outputText = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), outputText);
        process = new ProcessBuilder(executable.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        outputText = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), outputText);
        return outputText;
    }
}
