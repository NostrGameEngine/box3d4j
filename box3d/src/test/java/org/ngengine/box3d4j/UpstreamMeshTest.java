package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHollowBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreatePlatformMesh;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3IsSaneAABB;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3_allConcaveEdges;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

/**
 * The seven mesh construction subtests registered by upstream 804557e.
 */
final class UpstreamMeshTest {
    @Test
    void meshDenseStride() {
        b3MeshDef definition = valley();
        b3MeshData mesh = b3CreateMesh(definition, null, 0);
        assertValley(mesh, definition.vertices);
        assertEquals(0, mesh.degenerateCount);
        b3DestroyMesh(mesh);
    }

    @Test
    void meshFatStride() {
        b3MeshDef definition = valley();
        b3MeshData dense = b3CreateMesh(definition, null, 0);
        interleave(definition);
        b3MeshData fat = b3CreateMesh(definition, null, 0);
        assertValley(fat, definition.vertices);
        assertArrayEquals(B3MeshFormat.write(dense, false), B3MeshFormat.write(fat, false));
        b3DestroyMesh(fat);
        b3DestroyMesh(dense);
    }

    @Test
    void meshStrideWeld() {
        b3MeshDef definition = valley();
        b3Vec3[] expected = definition.vertices;
        definition.vertices = Arrays.copyOf(expected, 8);
        definition.vertices[6] = expected[1];
        definition.vertices[7] = expected[4];
        definition.indices[6] = 6;
        definition.indices[7] = 7;
        definition.indices[9] = 7;
        definition.vertexCount = 8;
        interleave(definition);
        definition.weldVertices = true;
        definition.weldTolerance = .01f;
        b3MeshData mesh = b3CreateMesh(definition, null, 0);
        assertValley(mesh, expected);
        b3DestroyMesh(mesh);
    }

    @Test
    void meshClockWise() {
        b3MeshDef definition = valley();
        b3MeshData ccw = b3CreateMesh(definition, null, 0);
        reverseWinding(definition);
        definition.clockWiseWinding = true;
        b3MeshData cw = b3CreateMesh(definition, null, 0);
        assertValley(cw, definition.vertices);
        assertArrayEquals(B3MeshFormat.write(ccw, false), B3MeshFormat.write(cw, false));
        b3DestroyMesh(cw);
        b3DestroyMesh(ccw);
    }

    @Test
    void meshClockWiseIgnored() {
        b3MeshDef definition = valley();
        reverseWinding(definition);
        b3MeshData mesh = b3CreateMesh(definition, null, 0);
        assertFalse(facesUp(mesh));
        b3DestroyMesh(mesh);
    }

    @Test
    void meshClockWiseStrideWeld() {
        b3MeshDef definition = valley();
        definition.weldVertices = true;
        definition.weldTolerance = .01f;
        b3MeshData ccw = b3CreateMesh(definition, null, 0);
        reverseWinding(definition);
        interleave(definition);
        definition.clockWiseWinding = true;
        b3MeshData cw = b3CreateMesh(definition, null, 0);
        assertValley(cw, definition.vertices);
        assertArrayEquals(B3MeshFormat.write(ccw, false), B3MeshFormat.write(cw, false));
        b3DestroyMesh(cw);
        b3DestroyMesh(ccw);
    }

    @Test
    void meshCreators() {
        b3Vec3 center = new b3Vec3(1, 2, 3);
        b3Vec3 extent = new b3Vec3(.5f, 1, 1.5f);
        b3MeshData[] meshes = { b3CreateGridMesh(4, 4, 1, 2, true),
                b3CreateWaveMesh(4, 4, 1, .5f, 1, 1), b3CreateTorusMesh(8, 6, 2, .5f),
                b3CreateBoxMesh(center, extent, true), b3CreateHollowBoxMesh(center, extent),
                b3CreatePlatformMesh(center, 2, 1, 2) };
        for (b3MeshData mesh : meshes) {
            assertNotNull(mesh);
            assertTrue(mesh.vertexCount >= 3);
            assertTrue(mesh.triangleCount >= 1);
            assertTrue(b3IsSaneAABB(mesh.bounds));
            b3DestroyMesh(mesh);
        }
    }

    private static b3MeshDef valley() {
        b3MeshDef definition = new b3MeshDef();
        definition.vertices = new b3Vec3[] { new b3Vec3(-1, 1, -1), new b3Vec3(0, 0, -1),
                new b3Vec3(1, 1, -1), new b3Vec3(-1, 1, 1), new b3Vec3(0, 0, 1), new b3Vec3(1, 1, 1) };
        definition.indices = new int[] { 0, 3, 1, 3, 4, 1, 1, 4, 2, 4, 5, 2 };
        definition.stride = 12;
        definition.vertexCount = 6;
        definition.triangleCount = 4;
        definition.identifyEdges = true;
        return definition;
    }

    private static void interleave(b3MeshDef definition) {
        ByteBuffer bytes = ByteBuffer.allocate(definition.vertexCount * 24).order(ByteOrder.nativeOrder());
        for (int i = 0; i < definition.vertexCount; i++) {
            b3Vec3 point = definition.vertices[i];
            bytes.putFloat(1000 + i).putFloat(point.x).putFloat(point.y).putFloat(point.z)
                    .putFloat(-1000).putFloat(-2000);
        }
        bytes.position(4);
        definition.vertexData = bytes;
        definition.stride = 24;
    }

    private static void reverseWinding(b3MeshDef definition) {
        for (int i = 0; i < definition.triangleCount; i++) {
            int index = 3 * i;
            int second = definition.indices[index + 1];
            definition.indices[index + 1] = definition.indices[index + 2];
            definition.indices[index + 2] = second;
        }
    }

    private static boolean facesUp(b3MeshData mesh) {
        for (b3MeshTriangle triangle : mesh.triangles) {
            b3Vec3 first = mesh.vertices[triangle.index1];
            b3Vec3 second = mesh.vertices[triangle.index2];
            b3Vec3 third = mesh.vertices[triangle.index3];
            if (b3Cross(b3Sub(second, first), b3Sub(third, first)).y <= 0) {
                return false;
            }
        }
        return true;
    }

    private static void assertValley(b3MeshData mesh, b3Vec3[] expected) {
        assertNotNull(mesh);
        assertEquals(6, mesh.vertexCount);
        assertEquals(4, mesh.triangleCount);
        for (int i = 0; i < expected.length; i++) {
            assertTrue(b3DistanceSquared(expected[i], mesh.vertices[i]) <= Math.ulp(1.0f));
        }
        assertTrue(facesUp(mesh));
        boolean concave = false;
        for (byte flags : mesh.flags) {
            concave |= (flags & b3_allConcaveEdges) != 0;
        }
        assertTrue(concave);
    }
}
