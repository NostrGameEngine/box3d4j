package org.box3d4j;

import static org.box3d4j.B3.b3AbsFloat;
import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateRevoluteJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Joint_GetAngularSeparation;
import static org.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3MaxFloat;
import static org.box3d4j.B3.b3Normalize;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3RevoluteJoint_GetAngle;
import static org.box3d4j.B3.b3RevoluteJoint_GetMotorTorque;
import static org.box3d4j.B3.b3Vec3_axisX;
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

final class WorldRevoluteJointParityTest {
    @Test
    void allBranchesMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3RevoluteJointDef d = b3DefaultRevoluteJointDef();
        l.add(f("defaults %08x %d %08x %08x %d %08x %08x %d %08x %08x", B(d.targetAngle),
                d.enableSpring ? 1 : 0, B(d.hertz), B(d.dampingRatio), d.enableLimit ? 1 : 0, B(d.lowerAngle),
                B(d.upperAngle), d.enableMotor ? 1 : 0, B(d.maxMotorTorque), B(d.motorSpeed)));
        b3WorldId w = W();
        b3BodyId a = D(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b3BodyId b = D(w, b3_dynamicBody, new b3Pos(2, -1, .5f), b3MakeQuatFromAxisAngle(b3Vec3_axisX, .4f));
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.p = new b3Vec3(.2f, 0, 0);
        d.base.localFrameB.p = new b3Vec3(-.1f, .3f, 0);
        b3JointId j = b3CreateRevoluteJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "pivot", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b = D(w, b3_dynamicBody, new b3Pos(), b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .8f));
        d = b3DefaultRevoluteJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.enableLimit = true;
        d.lowerAngle = -.2f;
        d.upperAngle = .2f;
        d.enableMotor = true;
        d.maxMotorTorque = 5;
        d.motorSpeed = -.7f;
        d.enableSpring = true;
        d.hertz = 3;
        d.dampingRatio = .6f;
        d.targetAngle = .1f;
        j = b3CreateRevoluteJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "axial", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_dynamicBody, new b3Pos(-.4f, .2f, 0), b3MakeQuatFromAxisAngle(b3Vec3_axisX, -.3f));
        b = D(w, b3_dynamicBody, new b3Pos(.6f, -.3f, .2f),
                b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(0, 1, 1)), .5f));
        d = b3DefaultRevoluteJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.p = new b3Vec3(.1f, 0, .2f);
        d.base.localFrameB.p = new b3Vec3(-.2f, .1f, 0);
        d.enableSpring = true;
        d.hertz = 4;
        d.dampingRatio = .8f;
        d.targetAngle = -.1f;
        d.enableLimit = true;
        d.lowerAngle = -.3f;
        d.upperAngle = .4f;
        d.enableMotor = true;
        d.maxMotorTorque = 7;
        d.motorSpeed = .5f;
        j = b3CreateRevoluteJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "combined", j, b);
        b3DestroyWorld(w);
        Path path = Path.of("tools/parity/box3d_world_revolute_joint_804557e.txt");
        List<String> current = Files.readAllLines(path);
        String[] pinned = probe().split("\\R");
        assertEquals(current.size(), l.size());
        assertEquals(current.size(), pinned.length);
        for (int i = 0; i < l.size(); ++i) {
            near(current.get(i), l.get(i));
            // f36d061 double-counted the axial impulse. Check all unaffected columns
            // against the live baseline in addition to the complete 804557e trace.
            if (i == 0) {
                near(pinned[i], l.get(i));
            } else {
                near(withoutTorque(pinned[i]), withoutTorque(l.get(i)));
            }
        }
    }

    private static void P(List<String> l, String n, b3JointId j, b3BodyId b) {
        b3Pos p = b3Body_GetPosition(b);
        b3Quat q = b3Body_GetRotation(b);
        b3Vec3 v = b3Body_GetLinearVelocity(b);
        b3Vec3 w = b3Body_GetAngularVelocity(b);
        b3Vec3 force = b3Joint_GetConstraintForce(j);
        b3Vec3 torque = b3Joint_GetConstraintTorque(j);
        l.add(f("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x"
                + " %08x %08x %08x %08x %08x %08x %08x",
                n, B(p.x), B(p.y), B(p.z), B(q.v.x), B(q.v.y), B(q.v.z), B(q.s), B(v.x), B(v.y), B(v.z),
                B(w.x), B(w.y), B(w.z), B(force.x), B(force.y), B(force.z), B(torque.x), B(torque.y),
                B(torque.z), B(b3RevoluteJoint_GetAngle(j)), B(b3RevoluteJoint_GetMotorTorque(j)),
                B(b3Joint_GetLinearSeparation(j)), B(b3Joint_GetAngularSeparation(j))));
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

    private static String withoutTorque(String row) {
        String[] columns = row.split("\\s+");
        assertEquals(24, columns.length);
        return String.join(" ", Arrays.copyOfRange(columns, 0, 17)) + " "
                + String.join(" ", Arrays.copyOfRange(columns, 20, 24));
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
            assertEquals(x, y, b3MaxFloat(32 * Math.ulp(x), 1e-3f * b3AbsFloat(x)), "token " + i);
        }
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_revolute_joint_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_revolute_joint_probe.c").toString());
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
