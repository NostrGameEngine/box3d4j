package org.box3d4j;

import static org.box3d4j.B3.b3AbsFloat;
import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreatePrismaticJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Joint_GetAngularSeparation;
import static org.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3MaxFloat;
import static org.box3d4j.B3.b3PrismaticJoint_GetMotorForce;
import static org.box3d4j.B3.b3PrismaticJoint_GetSpeed;
import static org.box3d4j.B3.b3PrismaticJoint_GetTranslation;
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

final class WorldPrismaticJointParityTest {
    @Test
    void allBranchesMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3PrismaticJointDef d = b3DefaultPrismaticJointDef();
        l.add(f("defaults %d %08x %08x %08x %d %08x %08x %d %08x %08x", d.enableSpring ? 1 : 0, B(d.hertz),
                B(d.dampingRatio), B(d.targetTranslation), d.enableLimit ? 1 : 0, B(d.lowerTranslation),
                B(d.upperTranslation), d.enableMotor ? 1 : 0, B(d.maxMotorForce), B(d.motorSpeed)));
        b3WorldId w = W();
        b3BodyId a = D(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b3BodyId b = D(w, b3_dynamicBody, new b3Pos(2, -1, .5f), b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .3f));
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.p = new b3Vec3(.2f, 0, 0);
        d.base.localFrameB.p = new b3Vec3(-.1f, .3f, 0);
        b3JointId j = b3CreatePrismaticJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "line", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b = D(w, b3_dynamicBody, new b3Pos(1.2f, 0, 0), b3Quat_identity);
        d = b3DefaultPrismaticJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.enableSpring = true;
        d.hertz = 3;
        d.dampingRatio = .6f;
        d.targetTranslation = .3f;
        d.enableLimit = true;
        d.lowerTranslation = -.2f;
        d.upperTranslation = .7f;
        d.enableMotor = true;
        d.maxMotorForce = 6;
        d.motorSpeed = -.5f;
        j = b3CreatePrismaticJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "axial", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_dynamicBody, new b3Pos(-.5f, .2f, 0), b3MakeQuatFromAxisAngle(b3Vec3_axisX, -.2f));
        b = D(w, b3_dynamicBody, new b3Pos(.8f, -.4f, .2f), b3MakeQuatFromAxisAngle(b3Vec3_axisY, .4f));
        d = b3DefaultPrismaticJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.p = new b3Vec3(.1f, 0, .2f);
        d.base.localFrameB.p = new b3Vec3(-.2f, .1f, 0);
        d.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .2f);
        d.enableSpring = true;
        d.hertz = 4;
        d.dampingRatio = .8f;
        d.targetTranslation = -.1f;
        d.enableLimit = true;
        d.lowerTranslation = -.3f;
        d.upperTranslation = .5f;
        d.enableMotor = true;
        d.maxMotorForce = 8;
        d.motorSpeed = .4f;
        j = b3CreatePrismaticJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "combined", j, b);
        b3DestroyWorld(w);
        JointReactionParity.check("prismatic", probe(), l, 14, 6,
                WorldPrismaticJointParityTest::near);
    }

    private static void P(List<String> l, String n, b3JointId j, b3BodyId b) {
        b3Pos p = b3Body_GetPosition(b);
        b3Quat q = b3Body_GetRotation(b);
        b3Vec3 v = b3Body_GetLinearVelocity(b);
        b3Vec3 w = b3Body_GetAngularVelocity(b);
        b3Vec3 force = b3Joint_GetConstraintForce(j);
        b3Vec3 torque = b3Joint_GetConstraintTorque(j);
        l.add(f("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x"
                + " %08x %08x %08x %08x %08x %08x %08x %08x",
                n, B(p.x), B(p.y), B(p.z), B(q.v.x), B(q.v.y), B(q.v.z), B(q.s), B(v.x), B(v.y), B(v.z),
                B(w.x), B(w.y), B(w.z), B(force.x), B(force.y), B(force.z), B(torque.x), B(torque.y),
                B(torque.z), B(b3PrismaticJoint_GetTranslation(j)), B(b3PrismaticJoint_GetSpeed(j)),
                B(b3PrismaticJoint_GetMotorForce(j)), B(b3Joint_GetLinearSeparation(j)),
                B(b3Joint_GetAngularSeparation(j))));
    }

    private static b3WorldId W() {
        b3WorldDef d = b3DefaultWorldDef();
        d.gravity = new b3Vec3();
        d.enableSleep = false;
        return b3CreateWorld(d);
    }

    private static b3BodyId D(b3WorldId w, int t, b3Pos p, b3Quat q) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = t;
        d.position = p;
        d.rotation = q;
        b3BodyId b = b3CreateBody(w, d);
        if (t == b3_dynamicBody) {
            b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
        }
        return b;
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
        assertEquals(e.length, a.length);
        for (int i = 0; i < e.length; i++) {
            if (!e[i].matches("[0-9a-f]{8}")) {
                assertEquals(e[i], a[i]);
                continue;
            }
            float x = Float.intBitsToFloat((int) Long.parseLong(e[i], 16));
            float y = Float.intBitsToFloat((int) Long.parseLong(a[i], 16));
            assertEquals(x, y, b3MaxFloat(64 * Math.ulp(x), 2e-3f * b3AbsFloat(x)), "token " + i);
        }
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_prismatic_joint_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_prismatic_joint_probe.c").toString());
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
