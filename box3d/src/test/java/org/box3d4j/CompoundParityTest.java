package org.box3d4j;

import static org.box3d4j.B3.b3CollideMoverAndCompound;
import static org.box3d4j.B3.b3ComputeCompoundAABB;
import static org.box3d4j.B3.b3ConvertBytesToCompound;
import static org.box3d4j.B3.b3ConvertCompoundToBytes;
import static org.box3d4j.B3.b3CreateCompound;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.box3d4j.B3.b3GetCompoundCapsule;
import static org.box3d4j.B3.b3GetCompoundChild;
import static org.box3d4j.B3.b3GetCompoundHull;
import static org.box3d4j.B3.b3GetCompoundMesh;
import static org.box3d4j.B3.b3GetCompoundSphere;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3MakeCompoundChildSweep;
import static org.box3d4j.B3.b3OverlapCompound;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3QueryCompound;
import static org.box3d4j.B3.b3RayCastCompound;
import static org.box3d4j.B3.b3ShapeCastCompound;
import static org.box3d4j.B3.b3Transform_identity;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class CompoundParityTest {
    @Test
    void ownershipSharingMaterialsOffsetsTreeAndAccessorsMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        lines.add("sizes 96 40 32 40 64 20 32");
        b3SurfaceMaterial m0 = b3DefaultSurfaceMaterial();
        m0.userMaterialId = 101;
        m0.customColor = 0x112233;
        b3SurfaceMaterial m1 = b3DefaultSurfaceMaterial();
        m1.friction = 0.4f;
        m1.restitution = 0.2f;
        m1.rollingResistance = 0.1f;
        m1.tangentVelocity = new b3Vec3(1, 2, 3);
        m1.userMaterialId = 202;
        m1.customColor = 0x445566;
        b3CompoundCapsuleDef c0 = new b3CompoundCapsuleDef();
        c0.capsule = new b3Capsule(new b3Vec3(-3, 0, 0), new b3Vec3(-2, 0, 0), 0.4f);
        c0.material = m0;
        b3CompoundCapsuleDef c1 = new b3CompoundCapsuleDef();
        c1.capsule = new b3Capsule(new b3Vec3(-1, 0, 0), new b3Vec3(), 0.5f);
        c1.material = m1;
        b3HullData box = b3MakeBoxHull(0.5f, 0.75f, 1.0f).base;
        b3CompoundHullDef h0 = new b3CompoundHullDef();
        h0.hull = box;
        h0.transform = new b3Transform(new b3Vec3(1, 0, 0), b3Quat_identity);
        h0.material = m0;
        b3CompoundHullDef h1 = new b3CompoundHullDef();
        h1.hull = box;
        h1.transform = new b3Transform(new b3Vec3(2, 1, 0), b3Quat_identity);
        h1.material = m1;
        b3MeshData grid = b3CreateGridMesh(2, 2, 1, 2, true);
        b3CompoundMeshDef me0 = mesh(grid, new b3Vec3(0, -1, 0), new b3Vec3(1, 1, 1), m0, m1);
        b3CompoundMeshDef me1 = mesh(grid, new b3Vec3(0, -2, 1), new b3Vec3(-1, 2, 0.5f), m0, m1);
        b3CompoundSphereDef s0 = new b3CompoundSphereDef();
        s0.sphere = new b3Sphere(new b3Vec3(3, 0, 0), 0.6f);
        s0.material = m1;
        b3CompoundSphereDef s1 = new b3CompoundSphereDef();
        s1.sphere = new b3Sphere(new b3Vec3(4, 1, 0), 0.7f);
        s1.material = m0;
        b3CompoundDef def = new b3CompoundDef();
        def.capsules = new b3CompoundCapsuleDef[] { c0, c1 };
        def.capsuleCount = 2;
        def.hulls = new b3CompoundHullDef[] { h0, h1 };
        def.hullCount = 2;
        def.meshes = new b3CompoundMeshDef[] { me0, me1 };
        def.meshCount = 2;
        def.spheres = new b3CompoundSphereDef[] { s0, s1 };
        def.sphereCount = 2;
        b3CompoundData compound = b3CreateCompound(def);
        lines.add(format("compound %016x %d %d %d %d %d %d %d %d %d %d %d %d %d %d", compound.version,
                compound.byteCount, compound.nodeOffset, compound.materialOffset, compound.materialCount,
                compound.capsuleOffset, compound.capsuleCount, compound.hullOffset, compound.hullCount,
                compound.sharedHullCount, compound.meshOffset, compound.meshCount, compound.sharedMeshCount,
                compound.sphereOffset, compound.sphereCount));
        addTree(lines, compound);
        for (int i = 0; i < compound.materialCount; ++i) {
            b3SurfaceMaterial m = compound.materials[i];
            lines.add(format("material %d %08x %08x %08x %08x %08x %08x %016x %08x", i, bits(m.friction),
                    bits(m.restitution), bits(m.rollingResistance), bits(m.tangentVelocity.x),
                    bits(m.tangentVelocity.y), bits(m.tangentVelocity.z), m.userMaterialId, m.customColor));
        }
        for (int i = 0; i < compound.capsuleCount; ++i) {
            b3CompoundCapsule x = b3GetCompoundCapsule(compound, i);
            lines.add(format("capsule %d %d %08x", i, x.materialIndex, bits(x.capsule.radius)));
            vec(lines, "c1", x.capsule.center1);
            vec(lines, "c2", x.capsule.center2);
        }
        for (int i = 0; i < compound.hullCount; ++i) {
            b3CompoundHull x = b3GetCompoundHull(compound, i);
            lines.add(format("hull %d %d %016x", i, x.materialIndex, x.hull.hash));
            vec(lines, "hp", x.transform.p);
        }
        for (int i = 0; i < compound.meshCount; ++i) {
            b3CompoundMesh x = b3GetCompoundMesh(compound, i);
            StringBuilder row = new StringBuilder(
                    format("mesh %d %016x %d", i, x.meshData.hash, x.materialCount));
            for (int m = 0; m < x.materialCount; ++m) {
                row.append(" ").append(x.materialIndices[m]);
            }
            lines.add(row.toString());
            vec(lines, "mp", x.transform.p);
            vec(lines, "ms", x.scale);
        }
        for (int i = 0; i < compound.sphereCount; ++i) {
            b3CompoundSphere x = b3GetCompoundSphere(compound, i);
            lines.add(format("sphere %d %d %08x", i, x.materialIndex, bits(x.sphere.radius)));
            vec(lines, "sp", x.sphere.center);
        }
        for (int i = 0; i < 8; ++i) {
            b3ChildShape x = b3GetCompoundChild(compound, i);
            StringBuilder row = new StringBuilder(format("child %d %d %d", i, x.type, x.materialCount));
            for (int m = 0; m < x.materialCount; ++m) {
                row.append(" ").append(x.materialIndices[m]);
            }
            lines.add(row.toString());
        }
        b3AABB bounds = b3ComputeCompoundAABB(compound,
                new b3Transform(new b3Vec3(1, 2, 3), b3Quat_identity));
        lines.add(format("bounds %08x %08x %08x %08x %08x %08x", bits(bounds.lowerBound.x),
                bits(bounds.lowerBound.y), bits(bounds.lowerBound.z), bits(bounds.upperBound.x),
                bits(bounds.upperBound.y), bits(bounds.upperBound.z)));
        addInteractions(lines, compound);
        byte[] blob = b3ConvertCompoundToBytes(compound);
        long hash = 1469598103934665603L;
        for (byte value : blob) {
            hash ^= value & 0xFFL;
            hash *= 1099511628211L;
        }
        lines.add(format("blob %d %016x", blob.length, hash));
        b3CompoundData loaded = b3ConvertBytesToCompound(blob, blob.length);
        lines.add(format("loaded %d", loaded != null ? 1 : 0));
        addTree(lines, loaded);
        addInteractions(lines, loaded);
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addInteractions(List<String> lines, b3CompoundData compound) {
        addCast(lines, "horizontal", b3RayCastCompound(compound,
                new b3RayCastInput(new b3Vec3(-6, 0, 0), new b3Vec3(12, 0, 0), 1)));
        addCast(lines, "vertical", b3RayCastCompound(compound,
                new b3RayCastInput(new b3Vec3(0.25f, 3, 0.25f), new b3Vec3(0, -7, 0), 1)));
        b3ShapeCastInput cast = new b3ShapeCastInput();
        cast.proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(-6, 0, 0) }, 1, 0.2f);
        cast.translation = new b3Vec3(12, 0, 0);
        cast.maxFraction = 1;
        addCast(lines, "shape", b3ShapeCastCompound(compound, cast));
        b3Vec3 point = new b3Vec3(3, 0, 0);
        b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { point }, 1, 0.1f);
        boolean overlap = b3OverlapCompound(compound, b3Transform_identity, proxy);
        point.y = 5;
        lines.add(format("overlap %d %d", overlap ? 1 : 0,
                b3OverlapCompound(compound, b3Transform_identity, proxy) ? 1 : 0));
        int[] queries = { 0 };
        b3QueryCompound(compound, new b3AABB(new b3Vec3(-10, -10, -10), new b3Vec3(10, 10, 10)),
                (b3CompoundData c, int index, Object context) -> {
                    lines.add(format("query %d %d", queries[0]++, index));
                    return true;
                }, null);
        lines.add(format("query-count %d", queries[0]));
        b3PlaneResult[] planes = new b3PlaneResult[8];
        int count = b3CollideMoverAndCompound(planes, 8, compound,
                new b3Capsule(new b3Vec3(2.8f, 0.8f, 0), new b3Vec3(3.2f, 0.8f, 0), 0.4f));
        lines.add(format("mover %d", count));
        for (int i = 0; i < count; ++i) {
            b3PlaneResult p = planes[i];
            lines.add(format("plane %d %08x %08x %08x %08x %08x %08x %08x", i, bits(p.plane.normal.x),
                    bits(p.plane.normal.y), bits(p.plane.normal.z), bits(p.plane.offset), bits(p.point.x),
                    bits(p.point.y), bits(p.point.z)));
        }
        vec(lines, "sweep", b3MakeCompoundChildSweep(new b3Transform(new b3Vec3(1, 2, 3), b3Quat_identity),
                new b3Transform(new b3Vec3(4, 5, 6), b3Quat_identity)).c1);
    }

    private static void addCast(List<String> lines, String label, b3CastOutput o) {
        lines.add(format("cast %s %d %08x %08x %08x %08x %08x %08x %08x %d %d %d %d", label, o.hit ? 1 : 0,
                bits(o.fraction), bits(o.point.x), bits(o.point.y), bits(o.point.z), bits(o.normal.x),
                bits(o.normal.y), bits(o.normal.z), o.iterations, o.triangleIndex, o.childIndex,
                o.materialIndex));
    }

    private static b3CompoundMeshDef mesh(b3MeshData data, b3Vec3 p, b3Vec3 scale,
            b3SurfaceMaterial... materials) {
        b3CompoundMeshDef d = new b3CompoundMeshDef();
        d.meshData = data;
        d.transform = new b3Transform(p, b3Quat_identity);
        d.scale = scale;
        d.materials = materials;
        d.materialCount = materials.length;
        return d;
    }

    private static void vec(List<String> lines, String label, b3Vec3 v) {
        lines.add(format("%s %08x %08x %08x", label, bits(v.x), bits(v.y), bits(v.z)));
    }

    private static void addTree(List<String> lines, b3CompoundData compound) {
        lines.add(format("tree %d %d", compound.nodeCount, compound.treeHeight));
        TreeParityOutput.nodes(lines, compound.tree.nodes, compound.nodeCount, null);
    }

    private static int bits(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String format(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Files.createDirectories(out);
        Path probe = out.resolve("box3d_compound_probe");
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
        c.add(root.resolve("tools/parity/box3d_compound_probe.c").toString());
        c.add("-pthread");
        c.add("-lm");
        c.add("-o");
        c.add(probe.toString());
        Process compile = new ProcessBuilder(c).directory(root.toFile()).redirectErrorStream(true).start();
        String co = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), co);
        Process run = new ProcessBuilder(probe.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
