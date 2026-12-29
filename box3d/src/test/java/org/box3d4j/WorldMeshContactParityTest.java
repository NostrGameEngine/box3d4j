package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetContactData;
import static org.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.box3d4j.B3.b3Body_GetPosition;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateGrid;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateHeightFieldShape;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateMeshShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyHeightField;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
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

final class WorldMeshContactParityTest {
    @Test
    void meshAndHeightSphereManifoldsMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        b3ShapeDef sd = b3DefaultShapeDef();
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
        b3WorldId w = b3CreateWorld(wd);
        b3MeshData mesh = null;
        b3HeightFieldData height = null;
        try {
            b3BodyDef bd = b3DefaultBodyDef();
            b3BodyId ground = b3CreateBody(w, bd);
            mesh = b3CreateGridMesh(2, 2, 2, 2, true);
            b3CreateMeshShape(ground, sd, mesh, new b3Vec3(1, 1, 1));
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(.4f, .9f, .3f);
            b3BodyId body = b3CreateBody(w, bd);
            b3CreateSphereShape(body, sd, sphere);
            b3World_Step(w, 0, 1);
            p(l, "mesh", body);
            b3World_Step(w, 1.0f / 60.0f, 4);
            v(l, "mesh-step", body);
            p(l, "mesh-step-contact", body);
            b3DestroyWorld(w);
            b3DestroyMesh(mesh);
            mesh = null;
            w = b3CreateWorld(wd);
            bd = b3DefaultBodyDef();
            ground = b3CreateBody(w, bd);
            height = b3CreateGrid(3, 3, new b3Vec3(2, 1, 2), false);
            b3CreateHeightFieldShape(ground, sd, height);
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(.4f, .9f, .3f);
            body = b3CreateBody(w, bd);
            b3CreateSphereShape(body, sd, sphere);
            b3World_Step(w, 0, 1);
            p(l, "height", body);
            b3World_Step(w, 1.0f / 60.0f, 4);
            v(l, "height-step", body);
            p(l, "height-step-contact", body);
            b3DestroyWorld(w);
            b3DestroyHeightField(height);
            height = null;
            w = b3CreateWorld(wd);
            bd = b3DefaultBodyDef();
            ground = b3CreateBody(w, bd);
            mesh = b3CreateGridMesh(2, 2, 2, 1, true);
            b3CreateMeshShape(ground, sd, mesh, new b3Vec3(1, 1, 1));
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(.4f, .4f, .3f);
            body = b3CreateBody(w, bd);
            b3CreateCapsuleShape(body, sd, new b3Capsule(new b3Vec3(-.5f, 0, 0), new b3Vec3(.5f, 0, 0), .5f));
            b3World_Step(w, 0, 1);
            p(l, "mesh-capsule", body);
            b3DestroyWorld(w);
            b3DestroyMesh(mesh);
            mesh = null;
            w = b3CreateWorld(wd);
            bd = b3DefaultBodyDef();
            ground = b3CreateBody(w, bd);
            height = b3CreateGrid(3, 3, new b3Vec3(2, 1, 2), false);
            b3CreateHeightFieldShape(ground, sd, height);
            bd.type = b3_dynamicBody;
            bd.position = new b3Pos(.4f, .45f, .3f);
            body = b3CreateBody(w, bd);
            b3CreateHullShape(body, sd, b3MakeBoxHull(.5f, .5f, .5f).base);
            b3World_Step(w, 0, 1);
            p(l, "height-hull", body);
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(w);
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
            if (height != null) {
                b3DestroyHeightField(height);
            }
        }
    }

    private static void p(List<String> l, String n, b3BodyId body) {
        b3ContactData[] d = new b3ContactData[1];
        int count = b3Body_GetContactData(body, d, 1);
        l.add(f("%s %d %d", n, count, count > 0 ? d[0].manifoldCount : 0));
        if (count == 0) {
            return;
        }
        for (int i = 0; i < d[0].manifoldCount; ++i) {
            b3Manifold m = d[0].manifolds[i];
            l.add(f("manifold %d %d %08x %08x %08x", i, m.pointCount, b(m.normal.x), b(m.normal.y),
                    b(m.normal.z)));
            for (int j = 0; j < m.pointCount; ++j) {
                b3ManifoldPoint p = m.points[j];
                l.add(f("point %d %08x %08x %08x %08x %08x %08x %08x %08x %d %d", j, b(p.anchorA.x),
                        b(p.anchorA.y), b(p.anchorA.z), b(p.anchorB.x), b(p.anchorB.y), b(p.anchorB.z),
                        b(p.separation), b(p.normalImpulse), p.featureId, p.triangleIndex));
            }
        }
    }

    private static void v(List<String> l, String n, b3BodyId body) {
        b3Pos p = b3Body_GetPosition(body);
        b3Vec3 v = b3Body_GetLinearVelocity(body);
        l.add(f("%s-pose %08x %08x %08x velocity %08x %08x %08x", n, b(p.x), b(p.y), b(p.z), b(v.x), b(v.y),
                b(v.z)));
    }

    private static int b(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String f(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_mesh_contact_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_mesh_contact_probe.c").toString());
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
