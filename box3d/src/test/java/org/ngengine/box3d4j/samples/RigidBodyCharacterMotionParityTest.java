package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetGravityScale;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearDamping;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Shape_GetFriction;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.junit.jupiter.api.Test;

/**
 * Executes the exact pinned C++ controller and the Java port through the same motion trace.
 */
final class RigidBodyCharacterMotionParityTest {
    @Test
    void controllerMotionMatchesPinnedUpstreamImplementation() throws Exception {
        assertEquals(nativeLines(), javaLines());
    }

    private static List<String> javaLines() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(0.0f, -0.5f, 0.0f);
            b3BodyId ground = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = 0.6f;
            b3BoxHull box = b3MakeBoxHull(20.0f, 0.5f, 20.0f);
            b3CreateHullShape(ground, shapeDef, box.base);

            RigidBodyCharacterController character = new RigidBodyCharacterController(world, new b3Pos(0.0f,
                    RigidBodyCharacterController.TOTAL_HEIGHT * 0.5f + 0.01f,
                    0.0f));
            List<String> lines = new ArrayList<>();
            add(lines, "initial", character);
            for (int i = 0; i < 6; ++i) {
                step(lines, "idle-" + (i + 1), character, world,
                        new b3Vec2());
            }
            for (int i = 0; i < 6; ++i) {
                step(lines, "walk-" + (i + 1), character, world,
                        new b3Vec2(1.0f, 0.0f));
            }
            character.sprint = true;
            for (int i = 0; i < 4; ++i) {
                step(lines, "sprint-" + (i + 1), character, world,
                        new b3Vec2(1.0f, 0.0f));
            }
            character.jump();
            add(lines, "jump", character);
            for (int i = 0; i < 6; ++i) {
                step(lines, "air-" + (i + 1), character, world,
                        new b3Vec2(1.0f, 0.0f));
            }
            return lines;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void step(List<String> lines, String name,
            RigidBodyCharacterController character,
            b3WorldId world, b3Vec2 throttle) {
        float timeStep = 1.0f / 60.0f;
        character.preStep(timeStep, new b3Vec3(0.0f, 0.0f, -1.0f),
                b3Vec3_axisX, throttle);
        b3World_Step(world, timeStep, 4);
        character.postStep(timeStep);
        add(lines, name, character);
    }

    private static void add(List<String> lines, String name,
            RigidBodyCharacterController character) {
        b3Pos p = b3Body_GetPosition(character.bodyId);
        b3Vec3 v = b3Body_GetLinearVelocity(character.bodyId);
        b3MassData mass = b3Body_GetMassData(character.bodyId);
        lines.add(String.format(Locale.ROOT,
                "%s %08x %08x %08x %08x %08x %08x %d %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                name, bits(p.x), bits(p.y), bits(p.z), bits(v.x), bits(v.y),
                bits(v.z), character.onGround ? 1 : 0,
                bits(character.groundNormal.x), bits(character.groundNormal.y),
                bits(character.groundNormal.z), bits(character.jumpCooldown),
                bits(b3Shape_GetFriction(character.feetBoxId)),
                bits(b3Body_GetGravityScale(character.bodyId)),
                bits(b3Body_GetLinearDamping(character.bodyId)), bits(mass.center.x),
                bits(mass.center.y), bits(mass.center.z)));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static List<String> nativeLines() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path sourcePath = root.resolve("vendor/box3d/samples/sample_character.cpp");
        String source = Files.readString(sourcePath, StandardCharsets.UTF_8);
        int start = source.indexOf("struct ClosestShapeCastContext");
        int end = source.indexOf("class RigidBodyCharacter : public Sample", start);
        assertTrue(start >= 0 && end > start,
                "unable to locate the pinned RigidbodyCharacter implementation");

        Path output = root.resolve("build/parity");
        Files.createDirectories(output);
        Files.writeString(output.resolve("box3d_character_controller.inc"),
                source.substring(start, end), StandardCharsets.UTF_8);
        Path executable = output.resolve("box3d_character_motion_probe");

        List<String> command = new ArrayList<>();
        command.add("clang++");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        command.add("-I" + output);
        command.add("-x");
        command.add("c");
        try (java.util.stream.Stream<Path> sources = Files.list(
                root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted(Comparator.naturalOrder()).map(Path::toString).forEach(command::add);
        }
        command.add("-x");
        command.add("c++");
        command.add(root.resolve(
                "tools/parity/box3d_character_motion_probe.cpp").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());

        Process process = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);

        process = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return List.of(text.split("\\R"));
    }
}
