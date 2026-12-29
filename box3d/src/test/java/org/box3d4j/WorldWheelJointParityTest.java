package org.box3d4j;

import static org.box3d4j.B3.b3AbsFloat;
import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWheelJoint;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWheelJointDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.box3d4j.B3.b3MaxFloat;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Vec3_axisX;
import static org.box3d4j.B3.b3Vec3_axisY;
import static org.box3d4j.B3.b3Vec3_axisZ;
import static org.box3d4j.B3.b3WheelJoint_GetSpinSpeed;
import static org.box3d4j.B3.b3WheelJoint_GetSpinTorque;
import static org.box3d4j.B3.b3WheelJoint_GetSteeringAngle;
import static org.box3d4j.B3.b3WheelJoint_GetSteeringTorque;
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

final class WorldWheelJointParityTest {
    @Test
    void allBranchesMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WheelJointDef d = b3DefaultWheelJointDef();
        l.add(f("defaults %d %08x %08x %d %08x %08x %d %08x %08x %d %08x %08x %08x %08x %d %08x %08x",
                d.enableSuspensionSpring ? 1 : 0, B(d.suspensionHertz), B(d.suspensionDampingRatio),
                d.enableSuspensionLimit ? 1 : 0, B(d.lowerSuspensionLimit), B(d.upperSuspensionLimit),
                d.enableSpinMotor ? 1 : 0, B(d.maxSpinTorque), B(d.spinSpeed), d.enableSteering ? 1 : 0,
                B(d.steeringHertz), B(d.steeringDampingRatio), B(d.targetSteeringAngle),
                B(d.maxSteeringTorque), d.enableSteeringLimit ? 1 : 0, B(d.lowerSteeringLimit),
                B(d.upperSteeringLimit)));
        b3WorldId w = W();
        b3BodyId a = D(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b3BodyId b = D(w, b3_dynamicBody, new b3Pos(1.4f, -.7f, .4f),
                b3MakeQuatFromAxisAngle(b3Vec3_axisY, .35f));
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.p = new b3Vec3(.2f, 0, 0);
        d.base.localFrameB.p = new b3Vec3(-.1f, .2f, 0);
        b3JointId j = b3CreateWheelJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "fixed", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b = D(w, b3_dynamicBody, new b3Pos(1.1f, .1f, 0), b3Quat_identity);
        d = b3DefaultWheelJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.suspensionHertz = 3;
        d.suspensionDampingRatio = .6f;
        d.enableSuspensionLimit = true;
        d.lowerSuspensionLimit = -.2f;
        d.upperSuspensionLimit = .5f;
        d.enableSpinMotor = true;
        d.maxSpinTorque = 7;
        d.spinSpeed = 2;
        j = b3CreateWheelJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "suspension", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b = D(w, b3_dynamicBody, new b3Pos(.3f, 0, 0), b3MakeQuatFromAxisAngle(b3Vec3_axisX, .6f));
        d = b3DefaultWheelJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.enableSteering = true;
        d.steeringHertz = 4;
        d.steeringDampingRatio = .7f;
        d.targetSteeringAngle = -.2f;
        d.maxSteeringTorque = 8;
        d.enableSteeringLimit = true;
        d.lowerSteeringLimit = -.35f;
        d.upperSteeringLimit = .25f;
        j = b3CreateWheelJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "steering", j, b);
        b3DestroyWorld(w);
        w = W();
        a = D(w, b3_dynamicBody, new b3Pos(-.4f, .2f, 0), b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -.2f));
        b = D(w, b3_dynamicBody, new b3Pos(.8f, -.3f, .25f), b3MakeQuatFromAxisAngle(b3Vec3_axisY, .45f));
        d = b3DefaultWheelJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.p = new b3Vec3(.1f, 0, .15f);
        d.base.localFrameB.p = new b3Vec3(-.2f, .1f, 0);
        d.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisX, .15f);
        d.suspensionHertz = 3.5f;
        d.suspensionDampingRatio = .8f;
        d.enableSuspensionLimit = true;
        d.lowerSuspensionLimit = -.25f;
        d.upperSuspensionLimit = .45f;
        d.enableSpinMotor = true;
        d.maxSpinTorque = 6;
        d.spinSpeed = -1.5f;
        d.enableSteering = true;
        d.steeringHertz = 5;
        d.steeringDampingRatio = .5f;
        d.targetSteeringAngle = .1f;
        d.maxSteeringTorque = 9;
        d.enableSteeringLimit = true;
        d.lowerSteeringLimit = -.3f;
        d.upperSteeringLimit = .4f;
        j = b3CreateWheelJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "combined", j, b);
        b3DestroyWorld(w);
        JointReactionParity.check("wheel", probe(), l, 14, 6,
                WorldWheelJointParityTest::near);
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
                B(torque.z), B(b3WheelJoint_GetSpinSpeed(j)), B(b3WheelJoint_GetSpinTorque(j)),
                B(b3WheelJoint_GetSteeringAngle(j)), B(b3WheelJoint_GetSteeringTorque(j)),
                B(b3Joint_GetLinearSeparation(j))));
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
        assertEquals(e.length, a.length, "expected:\n" + expected + "\nactual:\n" + actual);
        for (int i = 0; i < e.length; i++) {
            if (!e[i].matches("[0-9a-f]{8}")) {
                assertEquals(e[i], a[i]);
                continue;
            }
            float x = Float.intBitsToFloat((int) Long.parseLong(e[i], 16));
            float y = Float.intBitsToFloat((int) Long.parseLong(a[i], 16));
            assertEquals(x, y, b3MaxFloat(128 * Math.ulp(x), 3e-3f * b3AbsFloat(x)),
                    "token " + i + "\nexpected:\n" + expected + "\nactual:\n" + actual);
        }
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_wheel_joint_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_wheel_joint_probe.c").toString());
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
