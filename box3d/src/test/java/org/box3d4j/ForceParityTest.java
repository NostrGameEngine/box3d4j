package org.box3d4j;

import static org.box3d4j.B3.b3Body_ApplyAngularImpulse;
import static org.box3d4j.B3.b3Body_ApplyForce;
import static org.box3d4j.B3.b3Body_ApplyForceToCenter;
import static org.box3d4j.B3.b3Body_ApplyLinearImpulse;
import static org.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.box3d4j.B3.b3Body_ApplyTorque;
import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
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

final class ForceParityTest {
    @Test
    void forceTorqueAndImpulseAccumulationMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        b3WorldId w = b3CreateWorld(wd);
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            b3BodyId b = b3CreateBody(w, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.density = 2;
            b3CreateSphereShape(b, sd, new b3Sphere(new b3Vec3(), 1));
            b3Body_ApplyLinearImpulseToCenter(b, new b3Vec3(0, 3, 0), true);
            b3Body_ApplyAngularImpulse(b, new b3Vec3(0, 0, 4), true);
            b3Body_ApplyLinearImpulse(b, new b3Vec3(0, 2, 0), new b3Pos(1, 0, 0), true);
            v(l, "beforeV", b3Body_GetLinearVelocity(b));
            v(l, "beforeW", b3Body_GetAngularVelocity(b));
            b3Body_ApplyForceToCenter(b, new b3Vec3(10, 0, 0), true);
            b3Body_ApplyTorque(b, new b3Vec3(0, 2, 0), true);
            b3Body_ApplyForce(b, new b3Vec3(3, 0, 0), new b3Pos(0, 1, 0), true);
            b3World_Step(w, .25f, 2);
            v(l, "afterV", b3Body_GetLinearVelocity(b));
            v(l, "afterW", b3Body_GetAngularVelocity(b));
            b3Pos p = b3Body_GetPosition(b);
            l.add(f("pos %08x %08x %08x", x(p.x), x(p.y), x(p.z)));
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(w);
        }
    }

    private static int x(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String f(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static void v(List<String> l, String n, b3Vec3 v) {
        l.add(f("%s %08x %08x %08x", n, x(v.x), x(v.y), x(v.z)));
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_force_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_force_probe.c").toString());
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
