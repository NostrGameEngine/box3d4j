package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDebugDraw;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3World_Draw;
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

final class DebugDrawParityTest {
    @Test
    void distanceJointDebugPrimitivesMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        worldDef.createDebugShape = (b3DebugShape shape, Object context) -> new Object();
        worldDef.destroyDebugShape = (Object shape, Object context) -> {
        };
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId a = body(world, 0.0f);
            b3BodyId b = body(world, 2.0f);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = a;
            jointDef.base.bodyIdB = b;
            jointDef.length = 1.0f;
            jointDef.hertz = 2.0f;
            jointDef.minLength = 0.5f;
            jointDef.maxLength = 1.5f;
            jointDef.enableSpring = true;
            jointDef.enableLimit = true;
            b3CreateDistanceJoint(world, jointDef);

            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.drawShapes = true;
            draw.drawJoints = true;
            draw.DrawShapeFcn = (Object shape, b3WorldTransform transform, int color, Object context) -> true;
            draw.DrawSegmentFcn = (b3Pos p1, b3Pos p2, int color,
                    Object context) -> lines.add(String.format(Locale.ROOT,
                            "s %08x %08x %08x %08x %08x %08x %06x", bits(p1.x), bits(p1.y), bits(p1.z),
                            bits(p2.x), bits(p2.y), bits(p2.z), color & 0xFFFFFF));
            draw.DrawPointFcn = (b3Pos p, float size, int color,
                    Object context) -> lines.add(String.format(Locale.ROOT,
                            "p %08x %08x %08x %08x %06x", bits(p.x), bits(p.y), bits(p.z), bits(size),
                            color & 0xFFFFFF));
            b3World_Draw(world, draw, -1L);
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static b3BodyId body(b3WorldId world, float x) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(x, 0.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.25f));
        return body;
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_debug_draw_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList(
                "clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                "-I" + root.resolve("vendor/box3d/include"), "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_debug_draw_probe.c").toString());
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
