package org.box3d4j;

import static org.box3d4j.B3.b3CollideMoverAndMesh;
import static org.box3d4j.B3.b3CreateBoxMesh;
import static org.box3d4j.B3.b3CreateGridMesh;
import static org.box3d4j.B3.b3CreateHollowBoxMesh;
import static org.box3d4j.B3.b3CreateMesh;
import static org.box3d4j.B3.b3CreatePlatformMesh;
import static org.box3d4j.B3.b3CreateTorusMesh;
import static org.box3d4j.B3.b3CreateWaveMesh;
import static org.box3d4j.B3.b3GetHeight;
import static org.box3d4j.B3.b3OverlapMesh;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3QueryMesh;
import static org.box3d4j.B3.b3RayCastMesh;
import static org.box3d4j.B3.b3ShapeCastMesh;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class MeshParityTest {
    @Test
    void weldingBvhSortingMaterialsFlagsAndHashMatchUpstreamBitForBit() throws Exception {
        List<String> lines = new ArrayList<>();
        b3Vec3[] vertices = new b3Vec3[9];
        int index = 0;
        for (int z = 0; z < 3; ++z) {
            for (int x = 0; x < 3; ++x) {
                vertices[index++] = new b3Vec3(x - 1, 0.1f * x * z, z - 1);
            }
        }
        int[] indices = new int[24];
        byte[] materials = new byte[8];
        index = 0;
        int triangle = 0;
        for (int z = 0; z < 2; ++z) {
            for (int x = 0; x < 2; ++x) {
                int i1 = z * 3 + x;
                int i2 = i1 + 1;
                int i3 = i1 + 3;
                int i4 = i3 + 1;
                indices[index++] = i1;
                indices[index++] = i3;
                indices[index++] = i2;
                materials[triangle] = (byte) (triangle % 3);
                triangle++;
                indices[index++] = i2;
                indices[index++] = i3;
                indices[index++] = i4;
                materials[triangle] = (byte) (triangle % 3);
                triangle++;
            }
        }
        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = 9;
        def.indices = indices;
        def.triangleCount = 8;
        def.materialIndices = materials;
        def.identifyEdges = true;
        addMesh(lines, "sah", b3CreateMesh(def, null, 0));

        def = new b3MeshDef();
        def.vertices = new b3Vec3[] { new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(0, 0, 1),
                new b3Vec3(0.0001f, 0, 0), new b3Vec3(1, 0, 1) };
        def.vertexCount = 5;
        def.indices = new int[] { 0, 2, 1, 3, 4, 2 };
        def.triangleCount = 2;
        def.materialIndices = new byte[] { 4, 7 };
        def.weldVertices = true;
        def.weldTolerance = 0.001f;
        def.useMedianSplit = true;
        def.identifyEdges = true;
        addMesh(lines, "weld", b3CreateMesh(def, null, 0));
        addSummary(lines, "grid", b3CreateGridMesh(3, 2, 0.5f, 3, true));
        addSummary(lines, "wave", b3CreateWaveMesh(3, 2, 0.5f, 0.2f, 0.3f, 0.4f));
        addSummary(lines, "torus", b3CreateTorusMesh(4, 5, 2, 0.5f));
        addSummary(lines, "box", b3CreateBoxMesh(new b3Vec3(1, 2, 3), new b3Vec3(0.5f, 1, 1.5f), true));
        addSummary(lines, "hollow", b3CreateHollowBoxMesh(new b3Vec3(1, 2, 3), new b3Vec3(0.5f, 1, 1.5f)));
        addSummary(lines, "platform", b3CreatePlatformMesh(new b3Vec3(1, 2, 3), 2, 1, 3));
        addQueries(lines, b3CreateBoxMesh(new b3Vec3(), new b3Vec3(1, 1, 1), true));
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addQueries(List<String> lines, b3MeshData data) {
        b3Mesh shape = new b3Mesh(data, new b3Vec3(-2.0f, 1.5f, 0.5f));
        addCast(lines, "ray", b3RayCastMesh(shape,
                new b3RayCastInput(new b3Vec3(0, 3, 0), new b3Vec3(0, -6, 0), 1)));
        b3Vec3 point = new b3Vec3(0.2f, 3.0f, 0.1f);
        b3ShapeCastInput cast = new b3ShapeCastInput();
        cast.proxy = new b3ShapeProxy(new b3Vec3[] { point }, 1, 0.25f);
        cast.translation = new b3Vec3(0, -5, 0);
        cast.maxFraction = 1;
        cast.canEncroach = false;
        addCast(lines, "shape", b3ShapeCastMesh(shape, cast));
        b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { point }, 1, 0.25f);
        b3Transform transform = new b3Transform(new b3Vec3(0.2f, 1.45f, 0.1f), b3Quat_identity);
        boolean overlap = b3OverlapMesh(shape, transform, proxy);
        transform.p.y = -4.0f;
        lines.add(format("overlap %d %d", overlap ? 1 : 0, b3OverlapMesh(shape, transform, proxy) ? 1 : 0));
        b3PlaneResult[] planes = new b3PlaneResult[8];
        int planeCount = b3CollideMoverAndMesh(planes, 8, shape,
                new b3Capsule(new b3Vec3(-0.2f, 1.7f, 0), new b3Vec3(0.2f, 1.7f, 0), 0.3f));
        lines.add(format("mover %d", planeCount));
        for (int i = 0; i < planeCount; ++i) {
            b3PlaneResult p = planes[i];
            lines.add(format("plane %d %08x %08x %08x %08x %08x %08x %08x", i,
                    bits(p.plane.normal.x), bits(p.plane.normal.y), bits(p.plane.normal.z),
                    bits(p.plane.offset),
                    bits(p.point.x), bits(p.point.y), bits(p.point.z)));
        }
        int[] count = { 0 };
        b3QueryMesh(shape, new b3AABB(new b3Vec3(-0.5f, 1.4f, -0.5f), new b3Vec3(0.5f, 1.6f, 0.5f)),
                (b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, Object context) -> {
                    lines.add(format("query %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x", count[0],
                            triangleIndex, bits(a.x), bits(a.y), bits(a.z), bits(b.x), bits(b.y), bits(b.z),
                            bits(c.x), bits(c.y), bits(c.z)));
                    count[0] += 1;
                    return true;
                }, null);
        lines.add(format("query-count %d", count[0]));
    }

    private static void addCast(List<String> lines, String label, b3CastOutput output) {
        lines.add(format("cast %s %d %08x %08x %08x %08x %08x %08x %08x %d %d %d", label,
                output.hit ? 1 : 0, bits(output.fraction), bits(output.point.x), bits(output.point.y),
                bits(output.point.z),
                bits(output.normal.x), bits(output.normal.y), bits(output.normal.z), output.iterations,
                output.triangleIndex, output.materialIndex));
    }

    private static void addSummary(List<String> lines, String label, b3MeshData mesh) {
        int flagSum = 0;
        int materialSum = 0;
        for (int i = 0; i < mesh.triangleCount; ++i) {
            flagSum += mesh.flags[i] & 0xFF;
            materialSum += mesh.materialIndices[i] & 0xFF;
        }
        lines.add(format("proc %s %d %016x %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %d %d",
                label, mesh.byteCount, mesh.hash, mesh.nodeCount, mesh.vertexCount, mesh.triangleCount,
                mesh.treeHeight, bits(mesh.surfaceArea), bits(mesh.bounds.lowerBound.x),
                bits(mesh.bounds.lowerBound.y),
                bits(mesh.bounds.lowerBound.z), bits(mesh.bounds.upperBound.x),
                bits(mesh.bounds.upperBound.y),
                bits(mesh.bounds.upperBound.z), flagSum, materialSum));
    }

    private static void addMesh(List<String> lines, String label, b3MeshData mesh) {
        lines.add(format("%s %016x %d %016x %08x %d %d %d %d %d %d %d %d %d %d %d", label,
                mesh.version, mesh.byteCount, mesh.hash, bits(mesh.surfaceArea), mesh.treeHeight,
                mesh.degenerateCount,
                mesh.nodeOffset, mesh.nodeCount, mesh.vertexOffset, mesh.vertexCount, mesh.triangleOffset,
                mesh.triangleCount, mesh.materialOffset, mesh.materialCount, mesh.flagsOffset));
        lines.add(format("bounds %08x %08x %08x %08x %08x %08x height %d", bits(mesh.bounds.lowerBound.x),
                bits(mesh.bounds.lowerBound.y), bits(mesh.bounds.lowerBound.z),
                bits(mesh.bounds.upperBound.x),
                bits(mesh.bounds.upperBound.y), bits(mesh.bounds.upperBound.z), b3GetHeight(mesh)));
        for (int i = 0; i < mesh.nodeCount; ++i) {
            b3MeshNode n = mesh.nodes[i];
            int raw = n.isLeaf() ? 3 | n.triangleCount << 2 : n.axis | n.childOffset << 2;
            lines.add(format("n %d %08x %08x %08x %08x %08x %08x %d %d %d %d %d", i,
                    bits(n.lowerBound.x), bits(n.lowerBound.y), bits(n.lowerBound.z), bits(n.upperBound.x),
                    bits(n.upperBound.y), bits(n.upperBound.z), raw & 3, raw >>> 2, raw & 3, raw >>> 2,
                    n.triangleOffset));
        }
        for (int i = 0; i < mesh.vertexCount; ++i) {
            b3Vec3 v = mesh.vertices[i];
            lines.add(format("v %d %08x %08x %08x", i, bits(v.x), bits(v.y), bits(v.z)));
        }
        for (int i = 0; i < mesh.triangleCount; ++i) {
            b3MeshTriangle t = mesh.triangles[i];
            lines.add(format("t %d %d %d %d %d %02x", i, t.index1, t.index2, t.index3,
                    mesh.materialIndices[i] & 0xFF, mesh.flags[i] & 0xFF));
        }
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDir = root.resolve("build/parity");
        Files.createDirectories(outputDir);
        Path probe = outputDir.resolve("box3d_mesh_probe");
        List<String> command = new ArrayList<>();
        command.add("clang");
        command.add("-std=c17");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> stream = Files.list(root.resolve("vendor/box3d/src"))) {
            stream.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_mesh_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(probe.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String compileOutput = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), compileOutput);
        Process run = new ProcessBuilder(probe.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
