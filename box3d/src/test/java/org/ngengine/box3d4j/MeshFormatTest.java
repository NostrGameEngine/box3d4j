package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_MESH_VERSION;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHollowBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreatePlatformMesh;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

final class MeshFormatTest {
    @Test
    void nativeBlobsMatchProceduralAndStridedWeldedClockwiseMeshes() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("mesh-format.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(32, fixture.getInt());
        for (int i = 0; i < 32; i++) {
            assertEquals(i, fixture.getInt());
            int first = fixture.getInt();
            int second = fixture.getInt();
            int[] diagnostics = { -1, 123 };
            byte[] expected = new byte[fixture.getInt()];
            fixture.get(expected);
            b3MeshData mesh = create(i, diagnostics);
            assertNotNull(mesh, "sample=" + i);
            try {
                assertEquals(first, diagnostics[0], "diagnostics sample=" + i);
                assertEquals(second, diagnostics[1]);
                byte[] oldBlob = B3MeshPort.serialize(mesh, false);
                int[] packed = Arrays.stream(mesh.nodes).mapToInt((b3MeshNode node) -> node.data).toArray();
                byte[] cleared = expected.clone();
                Arrays.fill(cleared, 8, 16, (byte) 0);
                assertArrayEquals(cleared, B3MeshFormat.write(mesh, true), "native layout sample=" + i);
                assertArrayEquals(expected, B3MeshFormat.write(mesh, false), "native hash sample=" + i);
                assertArrayEquals(packed,
                        Arrays.stream(mesh.nodes).mapToInt((b3MeshNode node) -> node.data).toArray());
                assertArrayEquals(oldBlob, B3MeshPort.serialize(mesh, false));
                ByteBuffer nativeData = ByteBuffer.wrap(expected).order(ByteOrder.LITTLE_ENDIAN);
                assertEquals(B3_MESH_VERSION, mesh.version);
                assertEquals(nativeData.getLong(8), mesh.hash);
                assertEquals(expected.length, mesh.byteCount);
                assertEquals(nativeData.getInt(56), mesh.nodeOffset);
                assertEquals(nativeData.getInt(64), mesh.vertexOffset);
                assertEquals(nativeData.getInt(72), mesh.triangleOffset);
                assertEquals(nativeData.getInt(80), mesh.materialOffset);
                assertEquals(nativeData.getInt(88), mesh.flagsOffset);
                assertArrayEquals(expected, B3MeshPort.serialize(mesh, false),
                        "default serializer sample=" + i);
            } finally {
                b3DestroyMesh(mesh);
            }
        }
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void interleavedInputPreservesBufferStateAndRejectsInvalidStridesAndRanges() {
        b3MeshDef definition = raw(17);
        definition.vertexData.order(ByteOrder.BIG_ENDIAN);
        // Re-encode positions in the selected order, at a nonzero buffer position.
        ByteBuffer original = definition.vertexData;
        ByteBuffer reordered = ByteBuffer.allocate(original.remaining() + 8).order(ByteOrder.BIG_ENDIAN);
        reordered.position(8);
        for (int i = 0; i < definition.vertexCount; i++) {
            for (int axis = 0; axis < 3; axis++) {
                int offset = i * (int) definition.stride + 4 * axis;
                reordered.putFloat(8 + offset,
                        original.duplicate().order(ByteOrder.LITTLE_ENDIAN).getFloat(offset));
            }
        }
        definition.vertexData = reordered.asReadOnlyBuffer().order(ByteOrder.BIG_ENDIAN);
        b3MeshData mesh = b3CreateMesh(definition, null, 0);
        assertNotNull(mesh);
        b3DestroyMesh(mesh);
        assertEquals(8, definition.vertexData.position());
        assertEquals(ByteOrder.BIG_ENDIAN, definition.vertexData.order());
        for (long stride : new long[] { -1, 4, 13, 4097, Long.MAX_VALUE }) {
            definition.stride = stride;
            assertNull(b3CreateMesh(definition, null, 0));
        }
        definition.stride = 4096;
        assertNull(b3CreateMesh(definition, null, 0));
        definition = raw(16);
        definition.vertexData.limit(11);
        assertNull(b3CreateMesh(definition, null, 0));
        definition = raw(20);
        definition.indices[0] = -1;
        assertNull(b3CreateMesh(definition, null, 0));
    }

    private static b3MeshData create(int i, int[] diagnostics) {
        if (i < 4) {
            return b3CreateGridMesh(2 + i, 3, .5f, 3, true);
        }
        if (i < 8) {
            return b3CreateWaveMesh(2 + i, 3, .5f, .25f, .125f * (i - 3), .25f);
        }
        if (i < 12) {
            return b3CreateTorusMesh(4 + i % 3, 5, 2, .5f);
        }
        b3Vec3 center = new b3Vec3(.5f, -1, 2);
        b3Vec3 extent = new b3Vec3(1, 2, 3);
        if (i == 12) {
            return b3CreateBoxMesh(center, extent, true);
        }
        if (i == 13) {
            return b3CreateHollowBoxMesh(center, extent);
        }
        if (i < 16) {
            return b3CreatePlatformMesh(center, 2, 1, 3);
        }
        return b3CreateMesh(raw(i), diagnostics, 1);
    }

    private static b3MeshDef raw(int i) {
        b3MeshDef definition = new b3MeshDef();
        b3Vec3[] vertices = { new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(0, 0, 1),
                new b3Vec3(1, 0, 1), new b3Vec3(.0001f, 0, 0), new b3Vec3(2, 0, 0), new b3Vec3(3, 0, 0) };
        definition.stride = i % 4 == 0 ? 0 : 12 + 4 * (i % 3);
        int stride = definition.stride == 0 ? 12 : (int) definition.stride;
        definition.vertexData = ByteBuffer.allocate(7 * stride).order(ByteOrder.LITTLE_ENDIAN);
        for (int j = 0; j < 7; j++) {
            definition.vertexData.putFloat(j * stride, vertices[j].x);
            definition.vertexData.putFloat(j * stride + 4, vertices[j].y);
            definition.vertexData.putFloat(j * stride + 8, vertices[j].z);
        }
        definition.indices = new int[] { 0, 2, 1, 1, 2, 3, 4, 2, 1, 0, 1, 5, 1, 5, 6, 0, 0, 1 };
        definition.materialIndices = new byte[] { 0, (byte) 255, 2, 3, 4, 5 };
        definition.vertexCount = 7;
        definition.triangleCount = 6;
        definition.weldTolerance = .001f;
        definition.weldVertices = (i & 4) != 0;
        definition.useMedianSplit = (i & 2) != 0;
        definition.identifyEdges = (i & 8) != 0;
        definition.clockWiseWinding = (i & 1) != 0;
        return definition;
    }
}
