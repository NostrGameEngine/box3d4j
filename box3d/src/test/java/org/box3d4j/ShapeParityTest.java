package org.box3d4j;

import static org.box3d4j.B3.B3_PROXY_ID;
import static org.box3d4j.B3.b3Body_ComputeAABB;
import static org.box3d4j.B3.b3Body_GetInverseMass;
import static org.box3d4j.B3.b3Body_GetLocalCenterOfMass;
import static org.box3d4j.B3.b3Body_GetMass;
import static org.box3d4j.B3.b3Body_GetShapeCount;
import static org.box3d4j.B3.b3Body_GetShapes;
import static org.box3d4j.B3.b3Body_IsValid;
import static org.box3d4j.B3.b3Body_SetTransform;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyBody;
import static org.box3d4j.B3.b3DestroyShape;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3DynamicTree_GetCategoryBits;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Shape_AreContactEventsEnabled;
import static org.box3d4j.B3.b3Shape_AreHitEventsEnabled;
import static org.box3d4j.B3.b3Shape_ArePreSolveEventsEnabled;
import static org.box3d4j.B3.b3Shape_ComputeMassData;
import static org.box3d4j.B3.b3Shape_GetAABB;
import static org.box3d4j.B3.b3Shape_GetBody;
import static org.box3d4j.B3.b3Shape_GetDensity;
import static org.box3d4j.B3.b3Shape_GetFilter;
import static org.box3d4j.B3.b3Shape_GetFriction;
import static org.box3d4j.B3.b3Shape_GetRestitution;
import static org.box3d4j.B3.b3Shape_GetType;
import static org.box3d4j.B3.b3Shape_GetUserData;
import static org.box3d4j.B3.b3Shape_GetWorld;
import static org.box3d4j.B3.b3Shape_IsSensor;
import static org.box3d4j.B3.b3Shape_IsValid;
import static org.box3d4j.B3.b3Shape_SetFilter;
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

final class ShapeParityTest {
    @Test
    void convexShapeOwnershipMassAabbsAndProxiesMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(1, 2, 3);
            b3BodyId body = b3CreateBody(w, bd);
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.density = 2;
            sd.baseMaterial.friction = .25f;
            sd.baseMaterial.restitution = .75f;
            sd.filter.categoryBits = 4;
            sd.enableContactEvents = true;
            sd.enableHitEvents = true;
            sd.enablePreSolveEvents = true;
            Object user = new Object();
            sd.userData = user;
            b3Sphere sphere = new b3Sphere(new b3Vec3(1, 0, 0), 2);
            b3ShapeId s = b3CreateSphereShape(body, sd, sphere);
            b3BodyId sb = b3Shape_GetBody(s);
            b3WorldId sw = b3Shape_GetWorld(s);
            l.add(f("sphere %d %d %d %d %d body %d %d %d world %d %d sensor %d user %d", s.index1, s.world0,
                    s.generation, z(b3Shape_IsValid(s)), b3Shape_GetType(s), sb.index1, sb.world0,
                    sb.generation, sw.index1, (sw.generation - w.generation) & 0xffff, z(b3Shape_IsSensor(s)),
                    z(b3Shape_GetUserData(s) == user)));
            l.add(f("props %08x %08x %08x %d %d %d", b(b3Shape_GetDensity(s)), b(b3Shape_GetFriction(s)),
                    b(b3Shape_GetRestitution(s)), z(b3Shape_AreContactEventsEnabled(s)),
                    z(b3Shape_AreHitEventsEnabled(s)), z(b3Shape_ArePreSolveEventsEnabled(s))));
            a(l, "saabb", b3Shape_GetAABB(s));
            b3MassData sm = b3Shape_ComputeMassData(s);
            l.add(f("smass %08x", b(sm.mass)));
            v(l, "scenter", sm.center);
            l.add(f("bodymass %08x %08x", b(b3Body_GetMass(body)), b(b3Body_GetInverseMass(body))));
            v(l, "bcenter", b3Body_GetLocalCenterOfMass(body));
            sd.density = 3;
            sd.invokeContactCreation = false;
            b3Capsule cap = new b3Capsule(new b3Vec3(-1, 0, 0), new b3Vec3(1, 0, 0), .5f);
            b3ShapeId c = b3CreateCapsuleShape(body, sd, cap);
            b3Capsule tiny = new b3Capsule(new b3Vec3(0, 1, 0), new b3Vec3(0, 1, 0), .25f);
            b3ShapeId t = b3CreateCapsuleShape(body, sd, tiny);
            l.add(f("more %d %d %d %d %d %d types %d %d count %d", c.index1, c.world0, c.generation, t.index1,
                    t.world0, t.generation, b3Shape_GetType(c), b3Shape_GetType(t),
                    b3Body_GetShapeCount(body)));
            b3ShapeId[] ids = new b3ShapeId[4];
            int count = b3Body_GetShapes(body, ids, 4);
            StringBuilder order = new StringBuilder(f("order %d", count));
            for (int i = 0; i < count; ++i) {
                order.append(f(" %d:%d", ids[i].index1, ids[i].generation));
            }
            l.add(order.toString());
            b3BroadPhase bp = B3WorldPort.getBroadPhaseForTest(w);
            int sp = B3WorldPort.getShapeProxyKeyForTest(s);
            int cp = B3WorldPort.getShapeProxyKeyForTest(c);
            int tp = B3WorldPort.getShapeProxyKeyForTest(t);
            l.add(f("proxies %d %d %d tree %d moves %d", sp, cp, tp, bp.trees[b3_dynamicBody].proxyCount,
                    TreeParityOutput.countMoved(bp)));
            b3Filter filter = b3Shape_GetFilter(s);
            filter.categoryBits = 0x40;
            b3Shape_SetFilter(s, filter, true);
            l.add(f("category %016x moves %d",
                    b3DynamicTree_GetCategoryBits(bp.trees[b3_dynamicBody], B3_PROXY_ID(sp)),
                    TreeParityOutput.countMoved(bp)));
            b3Body_SetTransform(body, new b3Pos(10, 20, 30), b3Quat_identity);
            a(l, "moved", b3Shape_GetAABB(s));
            a(l, "bodybox", b3Body_ComputeAABB(body));
            b3DestroyShape(c, true);
            l.add(f("destroy %d count %d mass %08x", z(b3Shape_IsValid(c)), b3Body_GetShapeCount(body),
                    b(b3Body_GetMass(body))));
            b3DestroyBody(body);
            l.add(f("bodydead %d %d %d tree %d", z(b3Body_IsValid(body)), z(b3Shape_IsValid(s)),
                    z(b3Shape_IsValid(t)), bp.trees[b3_dynamicBody].proxyCount));
            b3BodyId body2 = b3CreateBody(w, bd);
            b3ShapeId r = b3CreateSphereShape(body2, sd, sphere);
            l.add(f("reuse %d %d %d", r.index1, r.world0, r.generation));
            b3DestroyBody(body2);
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(w);
        }
    }

    private static int b(float x) {
        return Float.floatToRawIntBits(x);
    }

    private static int z(boolean x) {
        return x ? 1 : 0;
    }

    private static String f(String p, Object... x) {
        return String.format(Locale.ROOT, p, x);
    }

    private static void v(List<String> l, String n, b3Vec3 x) {
        l.add(f("%s %08x %08x %08x", n, b(x.x), b(x.y), b(x.z)));
    }

    private static void a(List<String> l, String n, b3AABB x) {
        l.add(f("%s %08x %08x %08x %08x %08x %08x", n, b(x.lowerBound.x), b(x.lowerBound.y),
                b(x.lowerBound.z), b(x.upperBound.x), b(x.upperBound.y), b(x.upperBound.z)));
    }

    private static String probe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Path exe = out.resolve("box3d_shape_probe");
        Files.createDirectories(out);
        List<String> c = new ArrayList<>(Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off",
                "-DBOX3D_DISABLE_SIMD", "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(root.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(root.resolve("tools/parity/box3d_shape_probe.c").toString());
        c.addAll(Arrays.asList("-pthread", "-lm", "-o", exe.toString()));
        Process q = new ProcessBuilder(c).directory(root.toFile()).redirectErrorStream(true).start();
        String o = new String(q.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, q.waitFor(), o);
        q = new ProcessBuilder(exe.toString()).directory(root.toFile()).redirectErrorStream(true).start();
        o = new String(q.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, q.waitFor(), o);
        return o;
    }
}
