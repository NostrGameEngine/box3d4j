package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

final class RevisionCompatibilityTest {
    @Test
    void meshQueriesHonorOutputCapacityAndLeaveUnusedEntriesAlone() {
        b3Mesh mesh = new b3Mesh(B3.b3CreateGridMesh(3, 3, 1, 1, true), new b3Vec3(1, 1, 1));
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.5f);
        b3HullData hull = B3.b3MakeCubeHull(0.5f).base;
        b3Transform pose = new b3Transform(new b3Vec3(0, 0.49f, 0), B3.b3Quat_identity);
        b3Manifold extra = new b3Manifold();
        b3Manifold[] contacts = { null, extra };
        assertEquals(0, B3.b3CollideMeshAndSphere(contacts, 0, mesh, sphere, pose, true, true));
        assertEquals(1, B3.b3CollideMeshAndSphere(contacts, 1, mesh, sphere, pose, true, true));
        assertTrue(contacts[0].pointCount > 0);
        assertSame(extra, contacts[1]);
        assertEquals(1, B3.b3CollideMeshAndHull(contacts, 1, mesh, hull, pose, true, true));
        assertSame(extra, contacts[1]);
        assertThrows(IllegalArgumentException.class,
                () -> B3.b3CollideMeshAndHull(contacts, 3, mesh, hull, pose, true, true));
    }

    @Test
    void inconsistentVertexRingOffsetsAreRejected() {
        byte[] bytes = B3.b3CreateGridMesh(3, 3, 1, 1, true).toCurrentBytes();
        ByteBuffer data = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
        int rings = data.getInt(100);
        assertTrue(rings > 0);
        data.putInt(rings + 4, data.getInt(rings) - 2);
        data.putLong(8, 0);
        data.putLong(8, B3.b3Hash64NonZero(bytes, bytes.length));
        assertThrows(IllegalArgumentException.class, () -> b3MeshData.fromBytes(bytes));
    }

    @Test
    void compoundOwnsTheAdjacencyOfItsSharedMesh() {
        b3CompoundMeshDef child = new b3CompoundMeshDef();
        child.meshData = B3.b3CreateGridMesh(3, 3, 1, 1, true);
        child.materials = new b3SurfaceMaterial[] { B3.b3DefaultSurfaceMaterial() };
        child.materialCount = 1;
        b3CompoundDef def = new b3CompoundDef();
        def.meshes = new b3CompoundMeshDef[] { child };
        def.meshCount = 1;
        b3CompoundData compound = B3.b3CreateCompound(def);
        byte[] bytes = compound.toCurrentBytes();
        child.meshData.edgeAngles[0]++;
        assertArrayEquals(bytes, compound.toCurrentBytes());
        b3CompoundData decoded = B3.b3ConvertBytesToCompound(bytes, bytes.length);
        assertNotNull(decoded);
        assertNotNull(B3.b3GetMeshVertexFlags(decoded.meshes[0].meshData));
        assertArrayEquals(bytes, B3.b3ConvertCompoundToBytes(decoded));
    }

    @Test
    void currentAndBaselineCapturesCanReuseOneRecorder() {
        b3Recording recording = B3.b3CreateRecording(0);
        try {
            for (boolean current : new boolean[] { true, false, true }) {
                b3WorldDef def = B3.b3DefaultWorldDef();
                def.useCurrentRevision = current;
                b3WorldId world = B3.b3CreateWorld(def);
                try {
                    B3.b3World_StartRecording(world, recording);
                    B3.b3World_Step(world, 1.0f / 60, 4);
                    B3.b3World_StopRecording(world);
                    byte[] data = B3.b3Recording_GetData(recording);
                    ByteBuffer header = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
                    assertEquals(current ? 9 : 6, header.getShort(4));
                    assertEquals(current ? 11 : 9, header.getShort(6));
                    assertEquals(current ? 12 : 11, header.getInt(52));
                    assertTrue(B3.b3ValidateReplay(data, data.length, 1));
                    header.putInt(52, current ? 11 : 12);
                    assertThrows(IllegalArgumentException.class, () -> B3.b3CreatePlayer(data, data.length, 1));
                } finally {
                    B3.b3DestroyWorld(world);
                }
            }
        } finally {
            B3.b3DestroyRecording(recording);
        }
    }
}
