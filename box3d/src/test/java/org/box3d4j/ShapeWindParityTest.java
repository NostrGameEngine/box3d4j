package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3Shape_ApplyWind;
import static org.box3d4j.B3.b3Vec3_axisY;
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

final class ShapeWindParityTest {
    @Test
    void hullWindForceAndTorqueMatchUpstream() throws Exception {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        worldDef.enableSleep = false;
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.25f, -0.5f, 0.75f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.45f);
            bodyDef.linearVelocity = new b3Vec3(1.0f, -2.0f, 0.5f);
            bodyDef.angularVelocity = new b3Vec3(0.3f, -0.4f, 0.2f);
            b3BodyId body = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 2.0f;
            b3ShapeId shape = b3CreateHullShape(body, shapeDef, b3MakeBoxHull(0.4f, 0.6f, 0.8f).base);
            b3Shape_ApplyWind(shape, new b3Vec3(1.5f, -3.0f, 2.5f), 0.7f, 0.3f, 11.0f, true);
            b3World_Step(world, 1.0f / 60.0f, 2);

            b3Pos position = b3Body_GetPosition(body);
            b3Quat rotation = b3Body_GetRotation(body);
            b3Vec3 linearVelocity = b3Body_GetLinearVelocity(body);
            b3Vec3 angularVelocity = b3Body_GetAngularVelocity(body);
            String actual = String.format(Locale.ROOT,
                    "pose %08x %08x %08x rotation %08x %08x %08x %08x linear %08x %08x %08x angular"
                            + " %08x %08x %08x",
                    bits(position.x), bits(position.y), bits(position.z), bits(rotation.v.x),
                    bits(rotation.v.y),
                    bits(rotation.v.z), bits(rotation.s), bits(linearVelocity.x), bits(linearVelocity.y),
                    bits(linearVelocity.z), bits(angularVelocity.x), bits(angularVelocity.y),
                    bits(angularVelocity.z));
            assertEquals(runProbe(), actual);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_shape_wind_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2",
                "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> paths = Files.list(root.resolve("vendor/box3d/src"))) {
            paths.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_shape_wind_probe.c").toString());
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
