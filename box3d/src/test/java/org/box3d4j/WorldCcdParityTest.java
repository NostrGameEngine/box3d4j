package org.box3d4j;

import static org.box3d4j.B3.b3Body_ComputeAABB;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCompound;
import static org.box3d4j.B3.b3CreateCompoundShape;
import static org.box3d4j.B3.b3CreateGrid;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateHeightFieldShape;
import static org.box3d4j.B3.b3CreateMeshShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyCompound;
import static org.box3d4j.B3.b3DestroyHeightField;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3World_GetSensorEvents;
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

final class WorldCcdParityTest {
    @Test
    void convexContinuousCollisionMatchesUpstream() throws Exception {
        near(probe(), collisionTrace(false));
    }

    @Test
    void fullRadiusMatchesRevisedContinuousCollision() throws Exception {
        Path reference = Path.of("tools/parity/box3d_world_ccd_804557e.txt");
        near(Files.readString(reference).trim(), collisionTrace(true));
    }

    private static String collisionTrace(boolean fullRadius) {
        List<String> l = new ArrayList<>();
        b3WorldId w = createWorld(true, fullRadius);
        b3BodyId wall = S(w, b3_staticBody, 0, .5f, false, 0);
        b3BodyId fast = S(w, b3_dynamicBody, -2, .2f, false, 240);
        b3World_Step(w, 1f / 60, 4);
        P(l, "static", fast);
        b3DestroyWorld(w);
        w = createWorld(false, fullRadius);
        wall = S(w, b3_staticBody, 0, .5f, false, 0);
        fast = S(w, b3_dynamicBody, -2, .2f, false, 240);
        b3World_Step(w, 1f / 60, 4);
        P(l, "disabled", fast);
        b3DestroyWorld(w);
        w = createWorld(true, fullRadius);
        b3BodyId target = S(w, b3_dynamicBody, 0, .5f, false, 0);
        fast = S(w, b3_dynamicBody, -2, .2f, false, 240);
        b3World_Step(w, 1f / 60, 4);
        P(l, "nonbullet", fast);
        b3DestroyWorld(w);
        w = createWorld(true, fullRadius);
        target = S(w, b3_dynamicBody, 0, .5f, false, 0);
        fast = S(w, b3_dynamicBody, -2, .2f, true, 240);
        b3World_Step(w, 1f / 60, 4);
        P(l, "bullet", fast);
        P(l, "target", target);
        b3DestroyWorld(w);
        w = createWorld(true, fullRadius);
        target = S(w, b3_dynamicBody, 0, .5f, true, 0);
        fast = S(w, b3_dynamicBody, -2, .2f, true, 240);
        b3World_Step(w, 1f / 60, 4);
        P(l, "bullet_skip", fast);
        b3DestroyWorld(w);
        b3MeshData mesh = b3CreateGridMesh(2, 2, 2, 1, true);
        try {
            w = createWorld(true, fullRadius);
            b3BodyId ground = b3CreateBody(w, b3DefaultBodyDef());
            b3CreateMeshShape(ground, b3DefaultShapeDef(), mesh, new b3Vec3(1, 1, 1));
            fast = Y(w, 2);
            b3World_Step(w, 1f / 60, 4);
            P(l, "mesh", fast);
            b3DestroyWorld(w);
        } finally {
            b3DestroyMesh(mesh);
        }
        b3HeightFieldData height = b3CreateGrid(3, 3, new b3Vec3(2, 1, 2), false);
        try {
            w = createWorld(true, fullRadius);
            b3BodyId ground = b3CreateBody(w, b3DefaultBodyDef());
            b3CreateHeightFieldShape(ground, b3DefaultShapeDef(), height);
            fast = Y(w, 2);
            b3World_Step(w, 1f / 60, 4);
            P(l, "height", fast);
            b3DestroyWorld(w);
        } finally {
            b3DestroyHeightField(height);
        }
        b3CompoundHullDef hd = new b3CompoundHullDef();
        hd.hull = b3MakeBoxHull(.5f, .5f, .5f).base;
        hd.transform = new b3Transform(new b3Vec3(0, .3f, 0), b3Quat_identity);
        b3CompoundDef cd = new b3CompoundDef();
        cd.hulls = new b3CompoundHullDef[] { hd };
        cd.hullCount = 1;
        b3CompoundData compound = b3CreateCompound(cd);
        try {
            w = createWorld(true, fullRadius);
            b3BodyId ground = b3CreateBody(w, b3DefaultBodyDef());
            b3CreateCompoundShape(ground, b3DefaultShapeDef(), compound);
            fast = Y(w, 2);
            b3World_Step(w, 1f / 60, 4);
            P(l, "compound", fast);
            b3DestroyWorld(w);
        } finally {
            b3DestroyCompound(compound);
        }
        w = createWorld(true, fullRadius);
        b3BodyId ground = b3CreateBody(w, b3DefaultBodyDef());
        b3ShapeDef sensorDef = b3DefaultShapeDef();
        sensorDef.isSensor = true;
        b3ShapeId sensor = b3CreateSphereShape(ground, sensorDef, new b3Sphere(new b3Vec3(), .5f));
        fast = S(w, b3_dynamicBody, -2, .2f, false, 240);
        b3World_Step(w, 1f / 60, 4);
        b3SensorEvents e = b3World_GetSensorEvents(w);
        l.add(f("sensor1 %d %d %d %d", e.beginCount, e.endCount,
                e.beginCount > 0 ? e.beginEvents[0].sensorShapeId.index1 : 0,
                e.beginCount > 0 ? e.beginEvents[0].visitorShapeId.index1 : 0));
        b3World_Step(w, 1f / 60, 4);
        e = b3World_GetSensorEvents(w);
        l.add(f("sensor2 %d %d %d %d", e.beginCount, e.endCount,
                e.endCount > 0 ? e.endEvents[0].sensorShapeId.index1 : 0,
                e.endCount > 0 ? e.endEvents[0].visitorShapeId.index1 : 0));
        b3DestroyWorld(w);
        return String.join("\n", l);
    }

    private static b3WorldId createWorld(boolean continuous, boolean fullRadius) {
        b3WorldDef d = b3DefaultWorldDef();
        d.gravity = new b3Vec3();
        d.enableSleep = false;
        d.enableContinuous = continuous;
        d.useFullTOIRadius = fullRadius;
        return b3CreateWorld(d);
    }

    private static b3BodyId S(b3WorldId w, int type, float x, float radius, boolean bullet, float speed) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = type;
        d.position = new b3Pos(x, 0, 0);
        d.isBullet = bullet;
        d.linearVelocity = new b3Vec3(speed, 0, 0);
        b3BodyId b = b3CreateBody(w, d);
        b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), radius));
        return b;
    }

    private static b3BodyId Y(b3WorldId w, float y) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = b3_dynamicBody;
        d.position = new b3Pos(.25f, y, .25f);
        d.linearVelocity = new b3Vec3(0, -240, 0);
        b3BodyId b = b3CreateBody(w, d);
        b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .2f));
        return b;
    }

    private static void P(List<String> l, String n, b3BodyId b) {
        b3Pos p = b3Body_GetPosition(b);
        b3Vec3 v = b3Body_GetLinearVelocity(b);
        b3AABB a = b3Body_ComputeAABB(b);
        l.add(f("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", n, B(p.x), B(p.y), B(p.z),
                B(v.x), B(v.y), B(v.z), B(a.lowerBound.x), B(a.lowerBound.y), B(a.lowerBound.z),
                B(a.upperBound.x), B(a.upperBound.y), B(a.upperBound.z)));
    }

    private static int B(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String f(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static void near(String expected, String actual) {
        String[] e = expected.split("\\s+");
        String[] a = actual.split("\\s+");
        assertEquals(e.length, a.length, "expected:\n" + expected + "\nactual:\n" + actual);
        for (int i = 0; i < e.length; i++) {
            if (!e[i].matches("[0-9a-f]{8}")) {
                assertEquals(e[i], a[i]);
                continue;
            }
            float x = Float.intBitsToFloat((int) Long.parseLong(e[i], 16));
            float y = Float.intBitsToFloat((int) Long.parseLong(a[i], 16));
            assertEquals(x, y, 64 * Math.ulp(x),
                    "token " + i + "\nexpected:\n" + expected + "\nactual:\n" + actual);
        }
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_ccd_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_ccd_probe.c").toString());
        c.addAll(Arrays.asList("-pthread", "-lm", "-o", e.toString()));
        Process p = new ProcessBuilder(c).directory(r.toFile()).redirectErrorStream(true).start();
        String z = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), z);
        p = new ProcessBuilder(e.toString()).directory(r.toFile()).redirectErrorStream(true).start();
        z = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), z);
        return z;
    }
}
