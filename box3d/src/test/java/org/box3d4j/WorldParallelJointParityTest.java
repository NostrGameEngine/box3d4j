package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateParallelJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultParallelJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3Normalize;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Vec3_axisX;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3Vec3_axisZ;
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

final class WorldParallelJointParityTest {
    @Test
    void solverMatchesUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3ParallelJointDef d = b3DefaultParallelJointDef();
        l.add(f("defaults %08x %08x %08x", B(d.hertz), B(d.dampingRatio), B(d.maxTorque)));
        b3WorldId w = W();
        b3BodyId a = D(w, b3_staticBody, b3Quat_identity);
        b3BodyId b = D(w, b3_dynamicBody, b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1, 1, 0)), .8f));
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.hertz = 3;
        d.dampingRatio = .7f;
        d.maxTorque = 20;
        b3JointId j = b3CreateParallelJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "static", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_dynamicBody, b3MakeQuatFromAxisAngle(b3Vec3_axisX, -.4f));
        b = D(w, b3_dynamicBody, b3MakeQuatFromAxisAngle(b3Vec3_axisY, .6f));
        d = b3DefaultParallelJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .2f);
        d.hertz = 5;
        d.dampingRatio = .4f;
        d.maxTorque = 9;
        j = b3CreateParallelJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "dynamic", j, b);
        b3DestroyWorld(w);
        JointReactionParity.check("parallel", probe(), l, 8, 3,
                WorldParallelJointParityTest::assertNear);
    }

    private static void assertNear(String expected, String actual) {
        String[] e = expected.split("\\s+");
        String[] a = actual.split("\\s+");
        assertEquals(e.length, a.length);
        for (int i = 0; i < e.length; ++i) {
            if (!e[i].matches("[0-9a-f]{8}")) {
                assertEquals(e[i], a[i]);
                continue;
            }
            float x = Float.intBitsToFloat((int) Long.parseLong(e[i], 16));
            float y = Float.intBitsToFloat((int) Long.parseLong(a[i], 16));
            assertEquals(x, y, 4.0f * Math.ulp(x), "token " + i);
        }
    }

    private static b3WorldId W() {
        b3WorldDef d = b3DefaultWorldDef();
        d.gravity = new b3Vec3();
        d.enableSleep = false;
        return b3CreateWorld(d);
    }

    private static b3BodyId D(b3WorldId w, int t, b3Quat q) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = t;
        d.rotation = q;
        b3BodyId b = b3CreateBody(w, d);
        if (t == b3_dynamicBody) {
            b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
        }
        return b;
    }

    private static void P(List<String> l, String n, b3JointId j, b3BodyId b) {
        b3Quat q = b3Body_GetRotation(b);
        b3Vec3 w = b3Body_GetAngularVelocity(b);
        b3Vec3 t = b3Joint_GetConstraintTorque(j);
        l.add(f("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", n, B(q.v.x), B(q.v.y), B(q.v.z),
                B(q.s), B(w.x), B(w.y), B(w.z), B(t.x), B(t.y), B(t.z)));
    }

    private static int B(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String f(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_parallel_joint_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_parallel_joint_probe.c").toString());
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
