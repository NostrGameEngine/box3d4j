package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateMotorJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultMotorJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.box3d4j.B3.b3Joint_GetConstraintTorque;
import static org.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.box3d4j.B3.b3MakeQuatFromAxisAngle;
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

final class WorldMotorJointParityTest {
    @Test
    void solverMatchesUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3MotorJointDef d = b3DefaultMotorJointDef();
        lines.add(f("defaults %08x %08x %08x %08x %08x %08x %08x %08x", B(d.maxVelocityForce),
                B(d.maxVelocityTorque), B(d.linearHertz), B(d.linearDampingRatio), B(d.maxSpringForce),
                B(d.angularHertz), B(d.angularDampingRatio), B(d.maxSpringTorque)));
        b3WorldId w = W();
        b3BodyId a = Body(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b3BodyId b = Body(w, b3_dynamicBody, new b3Pos(), b3Quat_identity);
        d = b3DefaultMotorJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.linearVelocity = new b3Vec3(1, -2, .5f);
        d.maxVelocityForce = 20;
        d.angularVelocity = new b3Vec3(.3f, -.2f, .7f);
        d.maxVelocityTorque = 10;
        b3JointId j = b3CreateMotorJoint(w, d);
        b3World_Step(w, 1.0f / 60.0f, 4);
        P(lines, "velocity", j, b);
        b3DestroyWorld(w);
        w = W();
        a = Body(w, b3_staticBody, new b3Pos(), b3Quat_identity);
        b = Body(w, b3_dynamicBody, new b3Pos(2, -1, .5f), b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .7f));
        d = b3DefaultMotorJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.localFrameA.q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, .2f);
        d.base.localFrameB.p = new b3Vec3(.2f, .3f, 0);
        d.linearHertz = 4;
        d.linearDampingRatio = .8f;
        d.maxSpringForce = 80;
        d.angularHertz = 3;
        d.angularDampingRatio = .6f;
        d.maxSpringTorque = 25;
        j = b3CreateMotorJoint(w, d);
        b3World_Step(w, 1.0f / 60.0f, 4);
        P(lines, "spring", j, b);
        b3DestroyWorld(w);
        w = W();
        a = Body(w, b3_dynamicBody, new b3Pos(-1, .5f, 0), b3MakeQuatFromAxisAngle(b3Vec3_axisX, -.3f));
        b = Body(w, b3_dynamicBody, new b3Pos(1, -.5f, .2f), b3MakeQuatFromAxisAngle(b3Vec3_axisY, .4f));
        d = b3DefaultMotorJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.collideConnected = true;
        d.base.localFrameA.p = new b3Vec3(.1f, -.2f, .3f);
        d.base.localFrameB.p = new b3Vec3(-.2f, .1f, -.1f);
        d.linearVelocity = new b3Vec3(-.4f, .7f, .2f);
        d.maxVelocityForce = 12;
        d.angularVelocity = new b3Vec3(.2f, .1f, -.3f);
        d.maxVelocityTorque = 7;
        d.linearHertz = 2;
        d.linearDampingRatio = .5f;
        d.maxSpringForce = 30;
        d.angularHertz = 5;
        d.angularDampingRatio = .9f;
        d.maxSpringTorque = 15;
        j = b3CreateMotorJoint(w, d);
        b3World_Step(w, 1.0f / 60.0f, 4);
        P(lines, "combined", j, b);
        b3DestroyWorld(w);
        assertEquals(probe(), String.join("\n", lines));
    }

    private static b3WorldId W() {
        b3WorldDef d = b3DefaultWorldDef();
        d.gravity = new b3Vec3();
        d.enableSleep = false;
        return b3CreateWorld(d);
    }

    private static b3BodyId Body(b3WorldId w, int type, b3Pos p, b3Quat q) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = type;
        d.position = p;
        d.rotation = q;
        b3BodyId b = b3CreateBody(w, d);
        if (type == b3_dynamicBody) {
            b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
        }
        return b;
    }

    private static void P(List<String> l, String n, b3JointId j, b3BodyId b) {
        b3Pos p = b3Body_GetPosition(b);
        b3Quat q = b3Body_GetRotation(b);
        b3Vec3 v = b3Body_GetLinearVelocity(b);
        b3Vec3 w = b3Body_GetAngularVelocity(b);
        b3Vec3 force = b3Joint_GetConstraintForce(j);
        b3Vec3 torque = b3Joint_GetConstraintTorque(j);
        l.add(f("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x"
                + " %08x %08x %08x %08x",
                n, B(p.x), B(p.y), B(p.z), B(q.v.x), B(q.v.y), B(q.v.z), B(q.s), B(v.x), B(v.y), B(v.z),
                B(w.x), B(w.y), B(w.z), B(force.x), B(force.y), B(force.z), B(torque.x), B(torque.y),
                B(torque.z), B(b3Joint_GetLinearSeparation(j))));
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
        Path e = o.resolve("box3d_world_motor_joint_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_motor_joint_probe.c").toString());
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
