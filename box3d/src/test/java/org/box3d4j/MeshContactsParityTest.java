package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

/**
 * Compares native geometry hashes and all manifold fields from box3d_mesh_contacts_probe.c.
 */
final class MeshContactsParityTest {
    @Test
    void matchGeometryAndContactBits() throws IOException {
        List<String> rows = new ArrayList<>();
        trace(rows, 0, B3.b3CreateGridMesh(3, 3, 1, 1, true));
        trace(rows, 1, B3.b3CreateBoxMesh(new b3Vec3(), new b3Vec3(1, 1, 1), true));
        trace(rows, 2, B3.b3CreateHollowBoxMesh(new b3Vec3(), new b3Vec3(0.4f, 0.4f, 0.4f)));
        trace(rows, 3, B3.b3CreateGridMesh(4, 4, 0.5f, 1, false));
        trace(rows, 4, B3.b3CreateWaveMesh(9, 9, 0.25f, 0.4f, 1.5f, 1.25f));
        trace(rows, 5, B3.b3CreateGridMesh(12, 12, 0.1f, 1, true));
        for (int i = 0; i < 3; ++i) {
            b3HeightFieldData source = i == 0 ? B3.b3CreateGrid(4, 5, new b3Vec3(1, 1, 1), false)
                    : B3.b3CreateWave(9, 10, new b3Vec3(1, 2, 1), 0.4f, 0.7f, i == 2);
            byte[] bytes = source.toCurrentBytes();
            b3HeightFieldData field = b3HeightFieldData.fromBytes(bytes);
            assertArrayEquals(bytes, field.toCurrentBytes());
            rows.add(String.format(Locale.ROOT, "height %d %d %d %016x", i, field.byteCount,
                    field.vertexFlagOffset, field.hash));
        }
        List<String> expected = Files.readAllLines(Path.of("tools/parity/box3d_mesh_contacts_804557e.txt"));
        assertEquals(expected.size(), rows.size());
        for (int i = 0; i < rows.size(); ++i) {
            assertEquals(expected.get(i), rows.get(i), "row " + i);
        }
    }

    private static void trace(List<String> rows, int scene, b3MeshData source) {
        byte[] bytes = source.toCurrentBytes();
        b3MeshData data = b3MeshData.fromBytes(bytes);
        assertArrayEquals(bytes, data.toCurrentBytes());
        rows.add(String.format(Locale.ROOT, "mesh %d %d %d %d %d %016x", scene, data.byteCount,
                data.edgeAngleOffset, data.vertexFlagOffset, data.vertexRingOffset, data.hash));
        b3HullData hull = B3.b3MakeCubeHull(0.5f).base;
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.5f);
        b3Vec3[] centers = {
                new b3Vec3(0, 0.495f, 0), new b3Vec3(0.25f, 0.51f, 0.25f), new b3Vec3(0.02f, 0.4f, -0.02f),
                new b3Vec3(0.35f, 0.495f, 0.45f), new b3Vec3(1.1f, 0.25f, 1.1f), new b3Vec3(1.45f, 0.1f, 0),
                new b3Vec3(0, 1.49f, 0), new b3Vec3(0, 4, 0), new b3Vec3(0.5f, 0.3f, 0.5f), new b3Vec3()
        };
        for (int pose = 0; pose < centers.length; ++pose) {
            b3Vec3 scale = pose == 3 ? new b3Vec3(-1.25f, 1.5f, 0.75f) : new b3Vec3(1, 1, 1);
            b3Mesh mesh = new b3Mesh(data, scale);
            b3Transform xf = new b3Transform(centers[pose], B3.b3Quat_identity);
            if (pose == 3 || pose == 8) {
                xf.q = new b3Quat(0, 0, 0.28f, 0.96f);
            }
            int capacity = pose == 5 ? 1 : 8;
            for (int mode = 0; mode < 8; ++mode) {
                b3Manifold[] out = new b3Manifold[8];
                boolean speculative = (mode & 2) != 0;
                boolean ghosts = (mode & 4) != 0;
                int count = (mode & 1) != 0
                        ? B3.b3CollideMeshAndHull(out, capacity, mesh, hull, xf, speculative, ghosts)
                        : B3.b3CollideMeshAndSphere(out, capacity, mesh, sphere, xf, speculative, ghosts);
                StringBuilder row = new StringBuilder(scene + " " + pose + " " + mode + " " + count);
                for (int i = 0; i < count; ++i) {
                    vector(row, out[i].normal);
                    row.append(' ').append(out[i].pointCount);
                    for (int j = 0; j < out[i].pointCount; ++j) {
                        b3ManifoldPoint p = out[i].points[j];
                        vector(row, p.anchorA);
                        vector(row, p.anchorB);
                        value(row, p.separation);
                        row.append(' ').append(Integer.toUnsignedString(p.featureId));
                        row.append(' ').append(p.triangleIndex).append(' ').append(p.triangleFeature);
                        row.append(' ').append(p.meshFlags);
                    }
                }
                rows.add(row.toString());
            }
        }
    }

    private static void vector(StringBuilder row, b3Vec3 v) {
        value(row, v.x);
        value(row, v.y);
        value(row, v.z);
    }

    private static void value(StringBuilder row, float x) {
        row.append(String.format(Locale.ROOT, " %08x", Float.floatToRawIntBits(x)));
    }
}
