package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetContactData;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3World_GetContactEvents;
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

final class ContactSolverParityTest {
    @Test
    void staticDynamicSphereConstraintMatchesUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = 0.0f;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
            b3CreateSphereShape(ground, shapeDef, sphere);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(1.9f, 0.0f, 0.0f);
            bodyDef.linearVelocity = new b3Vec3(-2.0f, 0.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef.density = 1.0f;
            b3CreateSphereShape(body, shapeDef, sphere);

            b3World_Step(world, 1.0f / 60.0f, 4);
            b3Pos p = b3Body_GetPosition(body);
            lines.add(f("pose %08x %08x %08x", bits(p.x), bits(p.y), bits(p.z)));
            vector(lines, "linear", b3Body_GetLinearVelocity(body));
            vector(lines, "angular", b3Body_GetAngularVelocity(body));

            b3ContactData[] data = new b3ContactData[1];
            int count = b3Body_GetContactData(body, data, 1);
            b3Manifold manifold = data[0].manifolds[0];
            b3ManifoldPoint point = manifold.points[0];
            lines.add(f("contact %d %d %08x %08x %08x %08x", count, manifold.pointCount,
                    bits(point.normalImpulse), bits(point.totalNormalImpulse), bits(point.normalVelocity),
                    bits(point.separation)));
            vector(lines, "normal", manifold.normal);
        } finally {
            b3DestroyWorld(world);
        }

        worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        world = b3CreateWorld(worldDef);
        try {
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = 0.7f;
            shapeDef.baseMaterial.restitution = 0.5f;
            shapeDef.baseMaterial.userMaterialId = 11L;
            shapeDef.enableHitEvents = true;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
            b3CreateSphereShape(ground, shapeDef, sphere);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(1.95f, 0.0f, 0.0f);
            bodyDef.linearVelocity = new b3Vec3(-5.0f, 3.0f, 1.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef.density = 1.0f;
            shapeDef.baseMaterial.userMaterialId = 22L;
            b3CreateSphereShape(body, shapeDef, sphere);
            b3World_Step(world, 1.0f / 60.0f, 4);
            b3Pos p = b3Body_GetPosition(body);
            lines.add(f("friction-pose %08x %08x %08x", bits(p.x), bits(p.y), bits(p.z)));
            vector(lines, "friction-linear", b3Body_GetLinearVelocity(body));
            vector(lines, "friction-angular", b3Body_GetAngularVelocity(body));
            b3ContactData[] data = new b3ContactData[1];
            int count = b3Body_GetContactData(body, data, 1);
            b3Manifold manifold = data[0].manifolds[0];
            b3ManifoldPoint point = manifold.points[0];
            lines.add(f("friction-contact %d %08x %08x %08x", count, bits(point.normalImpulse),
                    bits(point.totalNormalImpulse), bits(point.normalVelocity)));
            vector(lines, "friction-impulse", manifold.frictionImpulse);
            lines.add(f("twist %08x", bits(manifold.twistImpulse)));
            b3ContactEvents events = b3World_GetContactEvents(world);
            b3ContactHitEvent hit = events.hitEvents[0];
            lines.add(f("hit %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %d %d", events.hitCount,
                    hit.shapeIdA.index1, hit.shapeIdB.index1, hit.contactId.index1, bits(hit.point.x),
                    bits(hit.point.y),
                    bits(hit.point.z), bits(hit.normal.x), bits(hit.normal.y), bits(hit.normal.z),
                    bits(hit.approachSpeed),
                    hit.userMaterialIdA, hit.userMaterialIdB));
        } finally {
            b3DestroyWorld(world);
        }

        worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        world = b3CreateWorld(worldDef);
        try {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = 0.0f;
            shapeDef.baseMaterial.restitution = 0.25f;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(-0.9f, 0.0f, 0.0f);
            bodyDef.linearVelocity = new b3Vec3(2.0f, 0.0f, 0.0f);
            b3BodyId bodyA = b3CreateBody(world, bodyDef);
            shapeDef.density = 1.0f;
            b3CreateSphereShape(bodyA, shapeDef, sphere);
            bodyDef.position = new b3Pos(0.9f, 0.0f, 0.0f);
            bodyDef.linearVelocity = new b3Vec3(-1.0f, 0.0f, 0.0f);
            b3BodyId bodyB = b3CreateBody(world, bodyDef);
            shapeDef.density = 2.0f;
            b3CreateSphereShape(bodyB, shapeDef, sphere);
            b3World_Step(world, 1.0f / 60.0f, 4);
            b3Pos p = b3Body_GetPosition(bodyA);
            lines.add(f("pair-a-pose %08x %08x %08x", bits(p.x), bits(p.y), bits(p.z)));
            vector(lines, "pair-a-linear", b3Body_GetLinearVelocity(bodyA));
            p = b3Body_GetPosition(bodyB);
            lines.add(f("pair-b-pose %08x %08x %08x", bits(p.x), bits(p.y), bits(p.z)));
            vector(lines, "pair-b-linear", b3Body_GetLinearVelocity(bodyB));
            b3ContactData[] data = new b3ContactData[1];
            int count = b3Body_GetContactData(bodyA, data, 1);
            b3Manifold manifold = data[0].manifolds[0];
            b3ManifoldPoint point = manifold.points[0];
            lines.add(f("pair-contact %d %08x %08x %08x", count, bits(point.normalImpulse),
                    bits(point.totalNormalImpulse), bits(point.normalVelocity)));
            vector(lines, "pair-normal", manifold.normal);
        } finally {
            b3DestroyWorld(world);
        }

        worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3(0.0f, -10.0f, 0.0f);
        world = b3CreateWorld(worldDef);
        try {
            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.position = new b3Pos(0.0f, -0.5f, 0.0f);
            b3BodyId ground = b3CreateBody(world, groundDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = 0.6f;
            shapeDef.baseMaterial.restitution = 0.0f;
            b3CreateHullShape(ground, shapeDef, b3MakeBoxHull(2.0f, 0.5f, 2.0f).base);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 0.45f, 0.0f);
            bodyDef.linearVelocity = new b3Vec3(1.0f, -2.0f, 0.5f);
            bodyDef.angularVelocity = new b3Vec3(0.1f, 0.2f, -0.15f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef.density = 1.0f;
            b3CreateHullShape(body, shapeDef, b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            b3World_Step(world, 1.0f / 60.0f, 4);
            b3Pos p = b3Body_GetPosition(body);
            b3Quat q = b3Body_GetRotation(body);
            lines.add(f("box-pose %08x %08x %08x %08x %08x %08x %08x", bits(p.x), bits(p.y), bits(p.z),
                    bits(q.v.x), bits(q.v.y), bits(q.v.z), bits(q.s)));
            vector(lines, "box-linear", b3Body_GetLinearVelocity(body));
            vector(lines, "box-angular", b3Body_GetAngularVelocity(body));
            b3ContactData[] data = new b3ContactData[1];
            int count = b3Body_GetContactData(body, data, 1);
            b3Manifold manifold = data[0].manifolds[0];
            lines.add(f("box-contact %d %d", count, manifold.pointCount));
            for (int i = 0; i < manifold.pointCount; ++i) {
                b3ManifoldPoint point = manifold.points[i];
                lines.add(f("box-point %d %08x %08x %08x", i, bits(point.normalImpulse),
                        bits(point.totalNormalImpulse), bits(point.normalVelocity)));
            }
            vector(lines, "box-friction", manifold.frictionImpulse);
            lines.add(f("box-twist %08x", bits(manifold.twistImpulse)));
        } finally {
            b3DestroyWorld(world);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String f(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static void vector(List<String> lines, String name, b3Vec3 value) {
        lines.add(f("%s %08x %08x %08x", name, bits(value.x), bits(value.y), bits(value.z)));
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_contact_solver_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> stream = Files.list(root.resolve("vendor/box3d/src"))) {
            stream.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_contact_solver_probe.c").toString());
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
