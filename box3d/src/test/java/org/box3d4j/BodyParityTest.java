package org.box3d4j;

import static org.box3d4j.B3.b3Body_Disable;
import static org.box3d4j.B3.b3Body_Enable;
import static org.box3d4j.B3.b3Body_EnableContactRecycling;
import static org.box3d4j.B3.b3Body_GetAngularDamping;
import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetGravityScale;
import static org.box3d4j.B3.b3Body_GetInverseMass;
import static org.box3d4j.B3.b3Body_GetJointCount;
import static org.box3d4j.B3.b3Body_GetLinearDamping;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetLocalPoint;
import static org.box3d4j.B3.b3Body_GetMass;
import static org.box3d4j.B3.b3Body_GetMassData;
import static org.box3d4j.B3.b3Body_GetMotionLocks;
import static org.box3d4j.B3.b3Body_GetName;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetShapeCount;
import static org.box3d4j.B3.b3Body_GetSleepThreshold;
import static org.box3d4j.B3.b3Body_GetType;
import static org.box3d4j.B3.b3Body_GetUserData;
import static org.box3d4j.B3.b3Body_GetWorld;
import static org.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.box3d4j.B3.b3Body_GetWorldPoint;
import static org.box3d4j.B3.b3Body_IsAwake;
import static org.box3d4j.B3.b3Body_IsBullet;
import static org.box3d4j.B3.b3Body_IsContactRecyclingEnabled;
import static org.box3d4j.B3.b3Body_IsEnabled;
import static org.box3d4j.B3.b3Body_IsSleepEnabled;
import static org.box3d4j.B3.b3Body_IsValid;
import static org.box3d4j.B3.b3Body_SetAngularDamping;
import static org.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3Body_SetBullet;
import static org.box3d4j.B3.b3Body_SetGravityScale;
import static org.box3d4j.B3.b3Body_SetLinearDamping;
import static org.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.box3d4j.B3.b3Body_SetMassData;
import static org.box3d4j.B3.b3Body_SetMotionLocks;
import static org.box3d4j.B3.b3Body_SetName;
import static org.box3d4j.B3.b3Body_SetSleepThreshold;
import static org.box3d4j.B3.b3Body_SetTransform;
import static org.box3d4j.B3.b3Body_SetType;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyBody;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class BodyParityTest {
    @Test
    void isolatedBodyLifecycleAndStateMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef sd = b3DefaultBodyDef();
            sd.position = new b3Pos(1, 2, 3);
            sd.linearVelocity = new b3Vec3(4, 5, 6);
            sd.name = "12345678901234567890";
            Object sud = new Object();
            sd.userData = sud;
            b3BodyId s = b3CreateBody(world, sd);
            lines.add(f("static %d %d %d %d %d %d %d %d %d %s %d", s.index1, s.world0, s.generation,
                    z(b3Body_IsValid(s)), b3Body_GetType(s), z(b3Body_IsAwake(s)), z(b3Body_IsEnabled(s)),
                    z(b3Body_IsSleepEnabled(s)), z(b3Body_IsContactRecyclingEnabled(s)), b3Body_GetName(s),
                    z(b3Body_GetUserData(s) == sud)));
            pos(lines, "spos", b3Body_GetPosition(s));
            vec(lines, "svel", b3Body_GetLinearVelocity(s));
            b3BodyDef dd = b3DefaultBodyDef();
            dd.type = b3_dynamicBody;
            dd.position = new b3Pos(10, 20, 30);
            dd.linearVelocity = new b3Vec3(1, 2, 3);
            dd.angularVelocity = new b3Vec3(4, 5, 6);
            dd.linearDamping = .25f;
            dd.angularDamping = .5f;
            dd.gravityScale = -2;
            dd.sleepThreshold = .75f;
            dd.isBullet = true;
            dd.allowFastRotation = true;
            dd.motionLocks.angularX = true;
            b3BodyId d = b3CreateBody(world, dd);
            b3WorldId owner = b3Body_GetWorld(d);
            lines.add(f("dynamic %d %d %d %d %d %d %d %d %d %d owner %d %d", d.index1, d.world0, d.generation,
                    z(b3Body_IsValid(d)), b3Body_GetType(d), z(b3Body_IsAwake(d)), z(b3Body_IsEnabled(d)),
                    z(b3Body_IsBullet(d)), b3Body_GetShapeCount(d), b3Body_GetJointCount(d), owner.index1,
                    owner.generation - world.generation));
            vec(lines, "dlin", b3Body_GetLinearVelocity(d));
            vec(lines, "dang", b3Body_GetAngularVelocity(d));
            lines.add(f("dtune %08x %08x %08x %08x", b(b3Body_GetLinearDamping(d)),
                    b(b3Body_GetAngularDamping(d)), b(b3Body_GetGravityScale(d)),
                    b(b3Body_GetSleepThreshold(d))));
            b3Body_SetAngularVelocity(d, new b3Vec3(7, 8, 9));
            b3Body_SetLinearVelocity(d, new b3Vec3(10, 11, 12));
            b3MotionLocks locks = new b3MotionLocks();
            locks.linearY = true;
            locks.angularZ = true;
            b3Body_SetMotionLocks(d, locks);
            locks = b3Body_GetMotionLocks(d);
            vec(lines, "mlinear", b3Body_GetLinearVelocity(d));
            vec(lines, "mangular", b3Body_GetAngularVelocity(d));
            lines.add(f("locks %d%d%d%d%d%d", z(locks.linearX), z(locks.linearY), z(locks.linearZ),
                    z(locks.angularX), z(locks.angularY), z(locks.angularZ)));
            b3Body_SetLinearDamping(d, 1.25f);
            b3Body_SetAngularDamping(d, 1.5f);
            b3Body_SetGravityScale(d, 3);
            b3Body_SetSleepThreshold(d, 2.25f);
            b3Body_SetBullet(d, false);
            b3Body_EnableContactRecycling(d, false);
            b3Body_SetName(d, null);
            lines.add(f("changed %08x %08x %08x %08x %d %d name=%s", b(b3Body_GetLinearDamping(d)),
                    b(b3Body_GetAngularDamping(d)), b(b3Body_GetGravityScale(d)),
                    b(b3Body_GetSleepThreshold(d)), z(b3Body_IsBullet(d)),
                    z(b3Body_IsContactRecyclingEnabled(d)), b3Body_GetName(d)));
            b3Body_SetTransform(d, new b3Pos(3, 4, 5), b3Quat_identity);
            pos(lines, "transform", b3Body_GetPosition(d));
            vec(lines, "local", b3Body_GetLocalPoint(d, new b3Pos(4, 6, 8)));
            pos(lines, "worldp", b3Body_GetWorldPoint(d, new b3Vec3(1, 2, 3)));
            b3MassData md = new b3MassData();
            md.mass = 4;
            md.center = new b3Vec3(1, 2, 3);
            md.inertia = new b3Matrix3(new b3Vec3(2, 0, 0), new b3Vec3(0, 4, 0), new b3Vec3(0, 0, 8));
            b3Body_SetMassData(d, md);
            b3MassData got = b3Body_GetMassData(d);
            lines.add(f("mass %08x %08x", b(b3Body_GetMass(d)), b(b3Body_GetInverseMass(d))));
            vec(lines, "center", got.center);
            pos(lines, "wcenter", b3Body_GetWorldCenterOfMass(d));
            b3Body_SetAwake(d, false);
            lines.add(f("sleep %d", z(b3Body_IsAwake(d))));
            vec(lines, "sleepv", b3Body_GetLinearVelocity(d));
            b3Body_SetAwake(d, true);
            lines.add(f("wake %d", z(b3Body_IsAwake(d))));
            b3Body_Disable(d);
            lines.add(f("disabled %d %d", z(b3Body_IsEnabled(d)), z(b3Body_IsAwake(d))));
            b3Body_Enable(d);
            lines.add(f("enabled %d %d", z(b3Body_IsEnabled(d)), z(b3Body_IsAwake(d))));
            b3Body_SetType(d, b3_staticBody);
            lines.add(f("type0 %d %d", b3Body_GetType(d), z(b3Body_IsAwake(d))));
            b3Body_SetType(d, b3_dynamicBody);
            lines.add(f("type2 %d %d", b3Body_GetType(d), z(b3Body_IsAwake(d))));
            b3DestroyBody(d);
            lines.add(f("dead %d", z(b3Body_IsValid(d))));
            b3BodyId r = b3CreateBody(world, dd);
            lines.add(f("reused %d %d %d %d", r.index1, r.world0, r.generation, z(b3Body_IsValid(r))));
            b3DestroyBody(r);
            b3DestroyBody(s);
            assertEquals(runProbe(), String.join("\n", lines));
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static int b(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static int z(boolean v) {
        return v ? 1 : 0;
    }

    private static String f(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static void vec(List<String> l, String n, b3Vec3 v) {
        l.add(f("%s %08x %08x %08x", n, b(v.x), b(v.y), b(v.z)));
    }

    private static void pos(List<String> l, String n, b3Pos v) {
        vec(l, n, v);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Files.createDirectories(out);
        Path probe = out.resolve("box3d_body_probe");
        List<String> c = new ArrayList<>();
        c.add("clang");
        c.add("-std=c17");
        c.add("-O2");
        c.add("-ffp-contract=off");
        c.add("-DBOX3D_DISABLE_SIMD");
        c.add("-I" + root.resolve("vendor/box3d/include"));
        c.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> s = Files.list(root.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(root.resolve("tools/parity/box3d_body_probe.c").toString());
        c.add("-pthread");
        c.add("-lm");
        c.add("-o");
        c.add(probe.toString());
        Process compile = new ProcessBuilder(c).directory(root.toFile()).redirectErrorStream(true).start();
        String co = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), co);
        Process run = new ProcessBuilder(probe.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String o = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), o);
        return o;
    }
}
