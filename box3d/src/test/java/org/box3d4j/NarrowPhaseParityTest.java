package org.box3d4j;

import static org.box3d4j.B3.b3Body_SetTransform;
import static org.box3d4j.B3.b3Contact_GetData;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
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
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class NarrowPhaseParityTest {
    @Test
    void convexContactManifoldsPersistenceAndDisjointCleanupMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId sb = body(w, b3_staticBody, 0);
            sphere(sb, 1);
            b3BodyId hit = body(w, b3_dynamicBody, 1.25f);
            sphere(hit, .5f);
            b3BodyId miss = body(w, b3_dynamicBody, 1.58f);
            sphere(miss, .5f);
            b3BodyId cb = body(w, b3_dynamicBody, 0);
            b3Capsule cap = new b3Capsule(new b3Vec3(0, -1, 0), new b3Vec3(0, 1, 0), .25f);
            b3CreateCapsuleShape(cb, b3DefaultShapeDef(), cap);
            step(w);
            dump(l, w, "first");
            step(w);
            dump(l, w, "second");
            b3Body_SetTransform(hit, new b3Pos(10, 0, 0), b3Quat_identity);
            step(w);
            dump(l, w, "moved");
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(w);
        }
    }

    private static void step(b3WorldId w) {
        B3WorldPort.updateBroadPhasePairsForTest(w);
        B3WorldPort.updateContactsForTest(w);
    }

    private static b3BodyId body(b3WorldId w, int t, float x) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = t;
        d.position = new b3Pos(x, 0, 0);
        return b3CreateBody(w, d);
    }

    private static void sphere(b3BodyId b, float r) {
        b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), r));
    }

    private static int q(float x) {
        return Float.floatToRawIntBits(x);
    }

    private static String f(String p, Object... x) {
        return String.format(Locale.ROOT, p, x);
    }

    private static void dump(List<String> l, b3WorldId w, String n) {
        List<b3ContactId> ids = B3WorldPort.getContactsForTest(w);
        l.add(f("%s %d pairs %d", n, ids.size(), B3WorldPort.getBroadPhaseForTest(w).pairSet.count));
        for (b3ContactId id : ids) {
            b3ContactData d = b3Contact_GetData(id);
            l.add(f("c %d %d %d-%d touch %d manifolds %d", id.index1, id.generation, d.shapeIdA.index1,
                    d.shapeIdB.index1, B3WorldPort.isContactTouchingForTest(id) ? 1 : 0, d.manifoldCount));
            for (int j = 0; j < d.manifoldCount; ++j) {
                b3Manifold m = d.manifolds[j];
                l.add(f("m %08x %08x %08x %d", q(m.normal.x), q(m.normal.y), q(m.normal.z), m.pointCount));
                for (int k = 0; k < m.pointCount; ++k) {
                    b3ManifoldPoint p = m.points[k];
                    l.add(f("p %08x %08x %08x %08x %08x %08x %08x %08x %d %d", q(p.anchorA.x), q(p.anchorA.y),
                            q(p.anchorA.z), q(p.anchorB.x), q(p.anchorB.y), q(p.anchorB.z), q(p.separation),
                            q(p.normalImpulse), p.featureId, p.persisted ? 1 : 0));
                }
            }
        }
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_narrow_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_narrow_probe.c").toString());
        c.addAll(Arrays.asList("-pthread", "-lm", "-o", e.toString()));
        Process p = new ProcessBuilder(c).directory(r.toFile()).redirectErrorStream(true).start();
        String x = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), x);
        p = new ProcessBuilder(e.toString()).directory(r.toFile()).redirectErrorStream(true).start();
        x = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), x);
        return x;
    }
}
