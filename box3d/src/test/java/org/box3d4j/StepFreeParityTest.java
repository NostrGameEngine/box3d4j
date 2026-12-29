package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3Body_GetRotation;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Shape_GetAABB;
import static org.box3d4j.B3.b3World_GetBodyEvents;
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

final class StepFreeParityTest {
    @Test
    void unconstrainedSubstepIntegrationAndMoveEventMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3(0, -10, 2);
        b3WorldId w = b3CreateWorld(wd);
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(10, 20, 30);
            bd.linearVelocity = new b3Vec3(1, 2, 3);
            bd.angularVelocity = new b3Vec3(.1f, -.2f, .3f);
            bd.linearDamping = .25f;
            bd.angularDamping = .5f;
            bd.gravityScale = 1.5f;
            bd.motionLocks.linearZ = true;
            Object ud = new Object();
            bd.userData = ud;
            b3BodyId b = b3CreateBody(w, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.density = 2;
            b3ShapeId s = b3CreateSphereShape(b, sd, new b3Sphere(new b3Vec3(1, 0, 0), .75f));
            b3World_Step(w, 1f / 60f, 4);
            b3Pos p = b3Body_GetPosition(b);
            b3Quat q = b3Body_GetRotation(b);
            l.add(f("pose %08x %08x %08x %08x %08x %08x %08x", x(p.x), x(p.y), x(p.z), x(q.v.x), x(q.v.y),
                    x(q.v.z), x(q.s)));
            v(l, "linear", b3Body_GetLinearVelocity(b));
            v(l, "angular", b3Body_GetAngularVelocity(b));
            b3BodyEvents e = b3World_GetBodyEvents(w);
            l.add(f("events %d %d %d %d", e.moveCount, e.moveEvents[0].bodyId.index1,
                    e.moveEvents[0].userData == ud ? 1 : 0, e.moveEvents[0].fellAsleep ? 1 : 0));
            b3AABB a = b3Shape_GetAABB(s);
            l.add(f("aabb %08x %08x %08x %08x %08x %08x moves %d", x(a.lowerBound.x), x(a.lowerBound.y),
                    x(a.lowerBound.z), x(a.upperBound.x), x(a.upperBound.y), x(a.upperBound.z),
                    TreeParityOutput.countMoved(B3WorldPort.getBroadPhaseForTest(w))));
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
        Path e = o.resolve("box3d_step_free_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_step_free_probe.c").toString());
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
