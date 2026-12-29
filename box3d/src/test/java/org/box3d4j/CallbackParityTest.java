package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3World_GetContactEvents;
import static org.box3d4j.B3.b3World_SetCustomFilterCallback;
import static org.box3d4j.B3.b3World_SetPreSolveCallback;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3_dynamicBody;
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

final class CallbackParityTest {
    @Test
    void customFilterAndPreSolveCallbacksMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        Object customContext = new Object();

        b3WorldId world = b3CreateWorld(worldDef);
        try {
            int[] call = new int[4];
            b3World_SetCustomFilterCallback(world, (b3ShapeId a, b3ShapeId b, Object context) -> {
                call[0]++;
                call[1] = a.index1;
                call[2] = b.index1;
                call[3] = context == customContext ? 1 : 0;
                return true;
            }, customContext);
            makePair(world, true, false);
            b3World_Step(world, 0.0f, 1);
            lines.add(f("custom-accept %d %d %d %d %d", call[0], call[1], call[2], call[3],
                    b3World_GetContactEvents(world).beginCount));
        } finally {
            b3DestroyWorld(world);
        }

        world = b3CreateWorld(worldDef);
        try {
            int[] call = new int[4];
            b3World_SetCustomFilterCallback(world, (b3ShapeId a, b3ShapeId b, Object context) -> {
                call[0]++;
                call[1] = a.index1;
                call[2] = b.index1;
                call[3] = context == customContext ? 1 : 0;
                return false;
            }, customContext);
            makePair(world, true, false);
            b3World_Step(world, 0.0f, 1);
            lines.add(f("custom-reject %d %d %d %d %d", call[0], call[1], call[2], call[3],
                    b3World_GetContactEvents(world).beginCount));
        } finally {
            b3DestroyWorld(world);
        }

        Object preSolveContext = new Object();
        world = b3CreateWorld(worldDef);
        try {
            int[] call = new int[4];
            b3Pos[] point = { new b3Pos() };
            b3Vec3[] normal = { new b3Vec3() };
            b3World_SetPreSolveCallback(world,
                    (b3ShapeId a, b3ShapeId b, b3Pos p, b3Vec3 n, Object context) -> {
                        call[0]++;
                        call[1] = a.index1;
                        call[2] = b.index1;
                        call[3] = context == preSolveContext ? 1 : 0;
                        point[0] = p;
                        normal[0] = n;
                        return false;
                    }, preSolveContext);
            makePair(world, false, true);
            b3World_Step(world, 0.0f, 1);
            lines.add(f("pre-reject %d %d %d %d %08x %08x %08x %08x %08x %08x %d", call[0], call[1], call[2],
                    call[3],
                    bits(point[0].x), bits(point[0].y), bits(point[0].z), bits(normal[0].x),
                    bits(normal[0].y), bits(normal[0].z),
                    b3World_GetContactEvents(world).beginCount));
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void makePair(b3WorldId world, boolean custom, boolean preSolve) {
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.enableCustomFiltering = custom;
        shapeDef.enablePreSolveEvents = preSolve;
        shapeDef.enableContactEvents = true;
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3CreateSphereShape(ground, shapeDef, sphere);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(1.9f, 0, 0);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, shapeDef, sphere);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String f(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_callback_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> stream = Files.list(root.resolve("vendor/box3d/src"))) {
            stream.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_callback_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
        process = new ProcessBuilder(executable.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return text;
    }
}
