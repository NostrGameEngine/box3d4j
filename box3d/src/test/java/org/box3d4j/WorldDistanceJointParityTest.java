package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetJointCount;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateFilterJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultFilterJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyJoint;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3DistanceJoint_GetCurrentLength;
import static org.box3d4j.B3.b3DistanceJoint_GetMotorForce;
import static org.box3d4j.B3.b3Joint_GetAngularSeparation;
import static org.box3d4j.B3.b3Joint_GetCollideConnected;
import static org.box3d4j.B3.b3Joint_GetConstraintForce;
import static org.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.box3d4j.B3.b3Joint_GetType;
import static org.box3d4j.B3.b3Joint_IsValid;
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

final class WorldDistanceJointParityTest {
    @Test
    void lifecycleAndSolverMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3DistanceJointDef defaults = b3DefaultDistanceJointDef();
        lines.add(f("defaults %08x %08x %08x %08x %08x %08x %d %d %d", B(defaults.length),
                B(defaults.lowerSpringForce), B(defaults.upperSpringForce), B(defaults.maxLength),
                B(defaults.base.constraintHertz), B(defaults.base.constraintDampingRatio),
                defaults.enableSpring ? 1 : 0, defaults.enableLimit ? 1 : 0, defaults.enableMotor ? 1 : 0));

        b3WorldId world = world();
        b3BodyId a = body(world, b3_staticBody, new b3Pos());
        b3BodyId b = body(world, b3_dynamicBody, new b3Pos(2, 0, 0));
        b3JointId joint = joint(world, a, b);
        lines.add(f("life %d %d %d %d %d", b3Joint_IsValid(joint) ? 1 : 0, b3Joint_GetType(joint),
                b3Body_GetJointCount(a), b3Body_GetJointCount(b),
                b3Joint_GetCollideConnected(joint) ? 1 : 0));
        b3World_Step(world, 1.0f / 60.0f, 4);
        print(lines, "rigid", joint, b);
        b3DestroyJoint(joint, true);
        lines.add(f("dead %d %d %d", b3Joint_IsValid(joint) ? 1 : 0,
                b3Body_GetJointCount(a), b3Body_GetJointCount(b)));
        b3FilterJointDef filterDef = b3DefaultFilterJointDef();
        filterDef.base.bodyIdA = a;
        filterDef.base.bodyIdB = b;
        joint = b3CreateFilterJoint(world, filterDef);
        b3Vec3 filterForce = b3Joint_GetConstraintForce(joint);
        lines.add(
                f("filter %d %d %d %d %08x %08x %08x", b3Joint_IsValid(joint) ? 1 : 0, b3Joint_GetType(joint),
                        b3Body_GetJointCount(a), b3Joint_GetCollideConnected(joint) ? 1 : 0, B(filterForce.x),
                        B(b3Joint_GetLinearSeparation(joint)), B(b3Joint_GetAngularSeparation(joint))));
        b3DestroyWorld(world);

        world = world();
        a = body(world, b3_staticBody, new b3Pos());
        b = body(world, b3_dynamicBody, new b3Pos(2, 0, 0));
        b3DistanceJointDef def = b3DefaultDistanceJointDef();
        def.base.bodyIdA = a;
        def.base.bodyIdB = b;
        def.enableSpring = true;
        def.length = 1;
        def.hertz = 3;
        def.dampingRatio = .7f;
        def.lowerSpringForce = -100;
        def.upperSpringForce = 100;
        joint = b3CreateDistanceJoint(world, def);
        b3World_Step(world, 1.0f / 60.0f, 4);
        print(lines, "spring", joint, b);
        b3DestroyWorld(world);

        world = world();
        a = body(world, b3_staticBody, new b3Pos());
        b = body(world, b3_dynamicBody, new b3Pos(2, 0, 0));
        def = b3DefaultDistanceJointDef();
        def.base.bodyIdA = a;
        def.base.bodyIdB = b;
        def.enableSpring = true;
        def.enableLimit = true;
        def.minLength = 1;
        def.maxLength = 3;
        def.enableMotor = true;
        def.motorSpeed = -1;
        def.maxMotorForce = 10;
        joint = b3CreateDistanceJoint(world, def);
        b3World_Step(world, 1.0f / 60.0f, 4);
        print(lines, "motor", joint, b);
        b3DestroyWorld(world);

        world = world();
        a = body(world, b3_staticBody, new b3Pos());
        b = body(world, b3_dynamicBody, new b3Pos(2, 0, 0));
        def = b3DefaultDistanceJointDef();
        def.base.bodyIdA = a;
        def.base.bodyIdB = b;
        def.base.localFrameB.p = new b3Vec3(0, .5f, 0);
        def.length = 1;
        joint = b3CreateDistanceJoint(world, def);
        b3World_Step(world, 1.0f / 60.0f, 4);
        print(lines, "offset", joint, b);
        b3DestroyWorld(world);

        assertEquals(probe(), String.join("\n", lines));
    }

    private static b3WorldId world() {
        b3WorldDef d = b3DefaultWorldDef();
        d.gravity = new b3Vec3();
        d.enableSleep = false;
        return b3CreateWorld(d);
    }

    private static b3BodyId body(b3WorldId w, int type, b3Pos p) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = type;
        d.position = p;
        b3BodyId b = b3CreateBody(w, d);
        if (type == b3_dynamicBody) {
            b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .5f));
        }
        return b;
    }

    private static b3JointId joint(b3WorldId w, b3BodyId a, b3BodyId b) {
        b3DistanceJointDef d = b3DefaultDistanceJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        return b3CreateDistanceJoint(w, d);
    }

    private static void print(List<String> lines, String name, b3JointId j, b3BodyId b) {
        b3Pos p = b3Body_GetPosition(b);
        b3Quat q = b3Body_GetRotation(b);
        b3Vec3 v = b3Body_GetLinearVelocity(b);
        b3Vec3 w = b3Body_GetAngularVelocity(b);
        b3Vec3 force = b3Joint_GetConstraintForce(j);
        lines.add(f("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                name, B(p.x), B(p.y), B(p.z), B(q.v.x), B(q.v.y), B(q.v.z), B(q.s), B(v.x), B(v.y), B(v.z),
                B(w.x), B(w.y), B(w.z), B(b3DistanceJoint_GetCurrentLength(j)), B(force.x), B(force.y),
                B(b3DistanceJoint_GetMotorForce(j))));
    }

    private static int B(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String f(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String probe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path exe = out.resolve("box3d_world_distance_joint_probe");
        Files.createDirectories(out);
        List<String> cmd = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(root.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(cmd::add);
        }
        cmd.add(root.resolve("tools/parity/box3d_world_distance_joint_probe.c").toString());
        cmd.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process p = new ProcessBuilder(cmd).directory(root.toFile()).redirectErrorStream(true).start();
        String text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), text);
        p = new ProcessBuilder(exe.toString()).directory(root.toFile()).redirectErrorStream(true).start();
        text = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), text);
        return text;
    }
}
