package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDebugDraw;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3World_Draw;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_staticBody;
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

final class ContactDebugDrawParityTest {
    @Test
    void contactNormalForceFrictionAndGraphPrimitivesMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            body(world, b3_staticBody, 0.0f, 1.0f);
            body(world, b3_dynamicBody, 1.25f, 0.5f);
            b3World_Step(world, 1.0f / 60.0f, 1);

            b3DebugDraw draw = draw(lines);
            lines.add("normal");
            draw.drawContactNormals = true;
            b3World_Draw(world, draw, -1L);

            draw = draw(lines);
            lines.add("force");
            draw.drawContactForces = true;
            b3World_Draw(world, draw, -1L);

            draw = draw(lines);
            lines.add("graph");
            draw.drawGraphColors = true;
            b3World_Draw(world, draw, -1L);
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static b3DebugDraw draw(List<String> lines) {
        b3DebugDraw draw = b3DefaultDebugDraw();
        draw.drawContacts = true;
        draw.DrawSegmentFcn = (b3Pos a, b3Pos b, int color,
                Object context) -> lines.add(String.format(Locale.ROOT,
                        "s %08x %08x %08x %08x %08x %08x %06x", bits(a.x), bits(a.y), bits(a.z),
                        bits(b.x), bits(b.y), bits(b.z), color & 0xFFFFFF));
        draw.DrawPointFcn = (b3Pos p, float size, int color,
                Object context) -> lines.add(String.format(Locale.ROOT,
                        "p %08x %08x %08x %08x %06x", bits(p.x), bits(p.y), bits(p.z), bits(size),
                        color & 0xFFFFFF));
        return draw;
    }

    private static void body(b3WorldId world, int type, float x, float radius) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = type;
        bodyDef.position = new b3Pos(x, 0.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), radius));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_contact_draw_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList(
                "clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                "-I" + root.resolve("vendor/box3d/include"), "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_contact_draw_probe.c").toString());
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
