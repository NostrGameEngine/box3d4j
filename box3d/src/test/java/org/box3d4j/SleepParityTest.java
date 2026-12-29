package org.box3d4j;

import static org.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.box3d4j.B3.b3Body_IsAwake;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyJoint;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3World_EnableSleeping;
import static org.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.box3d4j.B3.b3World_GetBodyEvents;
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
import org.junit.jupiter.api.Test;

final class SleepParityTest {
    @Test
    void isolatedBodySleepTransitionMatchesUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1.0f));
            for (int step = 1; step <= 40; ++step) {
                b3World_Step(world, 1.0f / 60.0f, 1);
                b3BodyEvents events = b3World_GetBodyEvents(world);
                if (!b3Body_IsAwake(body) || step == 1 || step == 30) {
                    lines.add(String.format("step %d awake %d awakeCount %d moves %d asleep %d", step,
                            b3Body_IsAwake(body) ? 1 : 0, b3World_GetAwakeBodyCount(world), events.moveCount,
                            events.moveCount > 0 ? (events.moveEvents[0].fellAsleep ? 1 : 0) : -1));
                }
            }
            b3Body_SetAwake(body, true);
            lines.add(String.format("wake %d %d", b3Body_IsAwake(body) ? 1 : 0,
                    b3World_GetAwakeBodyCount(world)));
            b3World_EnableSleeping(world, false);
            for (int step = 0; step < 40; ++step) {
                b3World_Step(world, 1.0f / 60.0f, 1);
            }
            lines.add(String.format("disabled %d %d", b3Body_IsAwake(body) ? 1 : 0,
                    b3World_GetAwakeBodyCount(world)));
            b3DestroyWorld(world);
            world = b3CreateWorld(worldDef);
            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos();
            b3BodyId bodyA = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
            b3CreateSphereShape(bodyA, shapeDef, sphere);
            bodyDef.position = new b3Pos(2, 0, 0);
            b3BodyId bodyB = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(bodyB, shapeDef, sphere);
            for (int step = 1; step <= 35; ++step) {
                b3World_Step(world, 1.0f / 60.0f, 1);
                if (!b3Body_IsAwake(bodyA)) {
                    b3BodyEvents events = b3World_GetBodyEvents(world);
                    lines.add(String.format("island %d %d %d %d %d %d", step, b3Body_IsAwake(bodyA) ? 1 : 0,
                            b3Body_IsAwake(bodyB) ? 1 : 0, b3World_GetAwakeBodyCount(world), events.moveCount,
                            events.moveCount > 0
                                    ? (events.moveEvents[0].fellAsleep ? 1 : 0)
                                            + (events.moveEvents[1].fellAsleep ? 1 : 0)
                                    : -1));
                    break;
                }
            }
            b3Body_ApplyLinearImpulseToCenter(bodyA, new b3Vec3(1, 0, 0), true);
            lines.add(String.format("island-wake %d %d %d", b3Body_IsAwake(bodyA) ? 1 : 0,
                    b3Body_IsAwake(bodyB) ? 1 : 0, b3World_GetAwakeBodyCount(world)));
            b3DestroyWorld(world);
            world = b3CreateWorld(worldDef);
            b3Sphere smallSphere = new b3Sphere(new b3Vec3(), .25f);
            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos();
            bodyA = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(bodyA, shapeDef, smallSphere);
            bodyDef.position = new b3Pos(2, 0, 0);
            bodyB = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(bodyB, shapeDef, smallSphere);
            bodyDef.position = new b3Pos(4, 0, 0);
            b3BodyId bodyC = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(bodyC, shapeDef, smallSphere);
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.base.bodyIdA = bodyA;
            jointDef.base.bodyIdB = bodyB;
            jointDef.length = 2;
            b3CreateDistanceJoint(world, jointDef);
            jointDef.base.bodyIdA = bodyB;
            jointDef.base.bodyIdB = bodyC;
            b3JointId removed = b3CreateDistanceJoint(world, jointDef);
            b3DestroyJoint(removed, true);
            for (int step = 1; step <= 31; ++step) {
                b3World_Step(world, 1.0f / 60.0f, 1);
                if (step >= 29) {
                    b3BodyEvents events = b3World_GetBodyEvents(world);
                    int fellAsleep = 0;
                    for (int i = 0; i < events.moveCount; ++i) {
                        if (events.moveEvents[i].fellAsleep) {
                            fellAsleep++;
                        }
                    }
                    lines.add(String.format("dirty %d %d %d %d %d %d %d", step, b3Body_IsAwake(bodyA) ? 1 : 0,
                            b3Body_IsAwake(bodyB) ? 1 : 0, b3Body_IsAwake(bodyC) ? 1 : 0,
                            b3World_GetAwakeBodyCount(world), events.moveCount, fellAsleep));
                }
            }
            b3DestroyWorld(world);
            world = b3CreateWorld(b3DefaultWorldDef());
            bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(0, -1, 0);
            b3BodyId ground = b3CreateBody(world, bodyDef);
            shapeDef = b3DefaultShapeDef();
            b3CreateHullShape(ground, shapeDef, b3MakeBoxHull(40, 1, 40).base);
            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            shapeDef = b3DefaultShapeDef();
            shapeDef.density = 100;
            b3BoxHull box = b3MakeBoxHull(.5f, .5f, .5f);
            for (int i = 0; i < 20; ++i) {
                float y = (2 * i + 1) * .5f;
                for (int j = i; j < 20; ++j) {
                    float x = (i + 1) * .5f + 2 * (j - i) * .5f - 10;
                    bodyDef.position = new b3Pos(x, y, 0);
                    b3BodyId stackBody = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(stackBody, shapeDef, box.base);
                }
            }
            for (int step = 1; step <= 300; ++step) {
                b3World_Step(world, 1f / 60, 4);
                if (step == 1 || step == 30 || step == 60 || step == 120 || step == 180 || step == 240
                        || step == 300) {
                    lines.add(String.format("pyramid %d awake %d", step, b3World_GetAwakeBodyCount(world)));
                }
            }
            assertEquals(runProbe(), String.join("\n", lines));
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_sleep_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> stream = Files.list(root.resolve("vendor/box3d/src"))) {
            stream.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_sleep_probe.c").toString());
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
