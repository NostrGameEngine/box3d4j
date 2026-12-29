package org.box3d4j;

import static org.box3d4j.B3.b3Body_GetContactData;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCompound;
import static org.box3d4j.B3.b3CreateCompoundShape;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyCompound;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3Quat_identity;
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

final class WorldCompoundContactParityTest {
    @Test
    void convexCompoundChildrenMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3ShapeDef sd = b3DefaultShapeDef();
        b3SurfaceMaterial mat = b3DefaultSurfaceMaterial();
        b3WorldId w = W();
        b3CompoundData c = null;
        b3MeshData mesh = null;
        try {
            b3CompoundSphereDef s = new b3CompoundSphereDef();
            s.sphere = new b3Sphere(new b3Vec3(2, 0, 0), 1);
            s.material = mat;
            b3CompoundDef cd = new b3CompoundDef();
            cd.spheres = new b3CompoundSphereDef[] { s };
            cd.sphereCount = 1;
            c = b3CreateCompound(cd);
            b3CreateCompoundShape(G(w), sd, c);
            b3BodyId b = D(w, new b3Pos(13.9f, 0, 0));
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1);
            b3CreateSphereShape(b, sd, sphere);
            b3World_Step(w, 0, 1);
            P(l, "sphere-child", b);
            b3DestroyWorld(w);
            b3DestroyCompound(c);
            c = null;
            w = W();
            b3CompoundHullDef h = new b3CompoundHullDef();
            h.hull = b3MakeBoxHull(.5f, .5f, .5f).base;
            h.transform = new b3Transform(new b3Vec3(2, 0, 0), b3Quat_identity);
            h.material = mat;
            cd = new b3CompoundDef();
            cd.hulls = new b3CompoundHullDef[] { h };
            cd.hullCount = 1;
            c = b3CreateCompound(cd);
            b3CreateCompoundShape(G(w), sd, c);
            b = D(w, new b3Pos(12, 1.4f, 0));
            b3CreateSphereShape(b, sd, sphere);
            b3World_Step(w, 0, 1);
            P(l, "hull-child", b);
            b3DestroyWorld(w);
            b3DestroyCompound(c);
            c = null;
            w = W();
            b3CompoundCapsuleDef cap = new b3CompoundCapsuleDef();
            cap.capsule = new b3Capsule(new b3Vec3(1.5f, 0, 0), new b3Vec3(2.5f, 0, 0), .5f);
            cap.material = mat;
            cd = new b3CompoundDef();
            cd.capsules = new b3CompoundCapsuleDef[] { cap };
            cd.capsuleCount = 1;
            c = b3CreateCompound(cd);
            b3CreateCompoundShape(G(w), sd, c);
            b = D(w, new b3Pos(12, .45f, 0));
            b3CreateHullShape(b, sd, b3MakeBoxHull(.5f, .5f, .5f).base);
            b3World_Step(w, 0, 1);
            P(l, "capsule-child", b);
            b3DestroyWorld(w);
            b3DestroyCompound(c);
            c = null;
            w = W();
            mesh = b3CreateGridMesh(2, 2, 2, 1, true);
            b3CompoundMeshDef md = new b3CompoundMeshDef();
            md.meshData = mesh;
            md.transform = new b3Transform(new b3Vec3(2, 0, 0), b3Quat_identity);
            md.scale = new b3Vec3(1, 1, 1);
            md.materials = new b3SurfaceMaterial[] { mat };
            md.materialCount = 1;
            cd = new b3CompoundDef();
            cd.meshes = new b3CompoundMeshDef[] { md };
            cd.meshCount = 1;
            c = b3CreateCompound(cd);
            b3CreateCompoundShape(G(w), sd, c);
            b = D(w, new b3Pos(12.4f, .9f, .3f));
            b3CreateSphereShape(b, sd, sphere);
            b3World_Step(w, 0, 1);
            P(l, "mesh-child", b);
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(w);
            if (c != null) {
                b3DestroyCompound(c);
            }
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
        }
    }

    private static b3WorldId W() {
        b3WorldDef d = b3DefaultWorldDef();
        d.gravity = new b3Vec3();
        return b3CreateWorld(d);
    }

    private static b3BodyId G(b3WorldId w) {
        b3BodyDef d = b3DefaultBodyDef();
        d.position = new b3Pos(10, 0, 0);
        return b3CreateBody(w, d);
    }

    private static b3BodyId D(b3WorldId w, b3Pos p) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = b3_dynamicBody;
        d.position = p;
        return b3CreateBody(w, d);
    }

    private static void P(List<String> l, String n, b3BodyId body) {
        b3ContactData[] d = new b3ContactData[2];
        int c = b3Body_GetContactData(body, d, 2);
        l.add(f("%s %d %d %d", n, c, c > 0 ? d[0].contactId.index1 : 0, c > 0 ? d[0].manifoldCount : 0));
        if (c == 0) {
            return;
        }
        for (int i = 0; i < d[0].manifoldCount; ++i) {
            b3Manifold m = d[0].manifolds[i];
            l.add(f("m %d %d %08x %08x %08x", i, m.pointCount, B(m.normal.x), B(m.normal.y), B(m.normal.z)));
            for (int j = 0; j < m.pointCount; ++j) {
                b3ManifoldPoint p = m.points[j];
                l.add(f("p %d %08x %08x %08x %08x %08x %08x %08x %d", j, B(p.anchorA.x), B(p.anchorA.y),
                        B(p.anchorA.z), B(p.anchorB.x), B(p.anchorB.y), B(p.anchorB.z), B(p.separation),
                        p.featureId));
            }
        }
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
        Path e = o.resolve("box3d_world_compound_contact_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_compound_contact_probe.c").toString());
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
