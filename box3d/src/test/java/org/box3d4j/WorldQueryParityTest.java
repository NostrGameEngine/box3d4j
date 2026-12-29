package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3World_CastRay;
import static org.box3d4j.B3.b3World_CastRayClosest;
import static org.box3d4j.B3.b3World_CastShape;
import static org.box3d4j.B3.b3World_GetBounds;
import static org.box3d4j.B3.b3World_OverlapAABB;
import static org.box3d4j.B3.b3World_OverlapShape;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_kinematicBody;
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

final class WorldQueryParityTest {
    @Test
    void boundsOverlapFilteringAndRayTraversalMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            s(w, b3_staticBody, 0, 1, 1, 11);
            s(w, b3_kinematicBody, 4, 1, 2, 22);
            s(w, b3_dynamicBody, 8, 1, 4, 33);
            b3AABB b = b3World_GetBounds(w);
            l.add(f("bounds %08x %08x %08x %08x %08x %08x", q(b.lowerBound.x), q(b.lowerBound.y),
                    q(b.lowerBound.z), q(b.upperBound.x), q(b.upperBound.y), q(b.upperBound.z)));
            b3QueryFilter filter = b3DefaultQueryFilter();
            b3AABB a = new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(10, 2, 2));
            StringBuilder x = new StringBuilder("aabb");
            StringBuilder aa = x;
            b3TreeStats st = b3World_OverlapAABB(w, a, filter, (b3ShapeId id, Object c) -> {
                aa.append(" ").append(id.index1);
                return true;
            }, null);
            x.append(f(" stats %d %d", st.nodeVisits, st.leafVisits));
            l.add(x.toString());
            filter.maskBits = 2;
            x = new StringBuilder("filtered");
            StringBuilder y = x;
            st = b3World_OverlapAABB(w, a, filter, (b3ShapeId id, Object c) -> {
                y.append(" ").append(id.index1);
                return true;
            }, null);
            x.append(f(" stats %d %d", st.nodeVisits, st.leafVisits));
            l.add(x.toString());
            filter = b3DefaultQueryFilter();
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 1.25f);
            x = new StringBuilder("overlap");
            StringBuilder z = x;
            st = b3World_OverlapShape(w, new b3Pos(4, 0, 0), proxy, filter, (b3ShapeId id, Object c) -> {
                z.append(" ").append(id.index1);
                return true;
            }, null);
            x.append(f(" stats %d %d", st.nodeVisits, st.leafVisits));
            l.add(x.toString());
            x = new StringBuilder("ray");
            StringBuilder ray = x;
            st = b3World_CastRay(w, new b3Pos(-3, 0, 0), new b3Vec3(15, 0, 0), filter,
                    (b3ShapeId id, b3Pos p, b3Vec3 n, float fr, long m, int ti, int ci, Object c) -> {
                        ray.append(f(" hit:%d:%08x:%08x:%08x:%08x:%08x:%08x:%08x:%d:%d:%d", id.index1, q(p.x),
                                q(p.y), q(p.z), q(n.x), q(n.y), q(n.z), q(fr), m, ti, ci));
                        return 1;
                    }, null);
            x.append(f(" stats %d %d", st.nodeVisits, st.leafVisits));
            l.add(x.toString());
            x = new StringBuilder("shape");
            StringBuilder cast = x;
            b3ShapeProxy cp = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, .25f);
            st = b3World_CastShape(w, new b3Pos(-3, 0, 0), cp, new b3Vec3(15, 0, 0), filter,
                    (b3ShapeId id, b3Pos p, b3Vec3 n, float fr, long m, int ti, int ci, Object c) -> {
                        cast.append(f(" hit:%d:%08x:%08x:%08x:%08x:%08x:%08x:%08x:%d:%d:%d", id.index1,
                                q(p.x), q(p.y), q(p.z), q(n.x), q(n.y), q(n.z), q(fr), m, ti, ci));
                        return 1;
                    }, null);
            x.append(f(" stats %d %d", st.nodeVisits, st.leafVisits));
            l.add(x.toString());
            b3RayResult r = b3World_CastRayClosest(w, new b3Pos(-3, 0, 0), new b3Vec3(15, 0, 0), filter);
            l.add(f("closest %d %d %08x %08x %08x %08x %08x %08x %08x %d %d %d stats %d %d", r.hit ? 1 : 0,
                    r.shapeId.index1, q(r.point.x), q(r.point.y), q(r.point.z), q(r.normal.x), q(r.normal.y),
                    q(r.normal.z), q(r.fraction), r.userMaterialId, r.triangleIndex, r.childIndex,
                    r.nodeVisits, r.leafVisits));
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(w);
        }
    }

    private static void s(b3WorldId w, int type, float x, float radius, long cat, long material) {
        b3BodyDef bd = b3DefaultBodyDef();
        bd.type = type;
        bd.position = new b3Pos(x, 0, 0);
        b3BodyId b = b3CreateBody(w, bd);
        b3ShapeDef sd = b3DefaultShapeDef();
        sd.filter.categoryBits = cat;
        sd.baseMaterial.userMaterialId = material;
        b3CreateSphereShape(b, sd, new b3Sphere(new b3Vec3(), radius));
    }

    private static int q(float x) {
        return Float.floatToRawIntBits(x);
    }

    private static String f(String p, Object... x) {
        return String.format(Locale.ROOT, p, x);
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_query_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_query_probe.c").toString());
        c.addAll(Arrays.asList("-pthread", "-lm", "-o", e.toString()));
        Process p = new ProcessBuilder(c).directory(r.toFile()).redirectErrorStream(true).start();
        String v = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), v);
        p = new ProcessBuilder(e.toString()).directory(r.toFile()).redirectErrorStream(true).start();
        v = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), v);
        return v;
    }
}
