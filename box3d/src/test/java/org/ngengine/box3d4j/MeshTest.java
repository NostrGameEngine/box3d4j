package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_MESH_VERSION;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndMesh;
import static org.ngengine.box3d4j.B3.b3ComputeMeshAABB;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHollowBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreatePlatformMesh;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3GetHeight;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangle;
import static org.ngengine.box3d4j.B3.b3OverlapMesh;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3QueryMesh;
import static org.ngengine.box3d4j.B3.b3RayCastMesh;
import static org.ngengine.box3d4j.B3.b3ShapeCastMesh;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_allFlatEdges;
import static org.ngengine.box3d4j.B3.b3_concaveEdge1;
import static org.ngengine.box3d4j.B3.b3_concaveEdge3;
import static org.ngengine.box3d4j.B3.b3_inverseConcaveEdge1;
import static org.ngengine.box3d4j.B3.b3_inverseConcaveEdge3;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class MeshTest {
    @Test
    void flattenedBvhUsesUpstreamChildOffsetsAndLeafTag() {
        b3MeshData mesh = new b3MeshData();
        mesh.version = B3_MESH_VERSION;
        mesh.nodes = new b3MeshNode[5];
        for (int i = 0; i < mesh.nodes.length; ++i) {
            mesh.nodes[i] = new b3MeshNode();
        }
        mesh.nodes[0].axis = 0;
        mesh.nodes[0].childOffset = 2;
        mesh.nodes[1].type = 3;
        mesh.nodes[1].triangleCount = 1;
        mesh.nodes[2].axis = 1;
        mesh.nodes[2].childOffset = 2;
        mesh.nodes[3].type = 3;
        mesh.nodes[3].triangleCount = 2;
        mesh.nodes[4].type = 3;
        mesh.nodes[4].triangleCount = 1;
        mesh.nodeCount = mesh.nodes.length;
        mesh.treeHeight = 2;

        assertEquals(2, b3GetHeight(mesh));
        assertTrue(mesh.nodes[1].isLeaf());
        assertEquals(0, b3GetHeight(new b3MeshData()));
    }

    @Test
    void meshAabbAndNegativeScaleTriangleMatchUpstreamWindingRules() {
        b3MeshData data = new b3MeshData();
        data.bounds = new b3AABB(new b3Vec3(-1, -2, -3), new b3Vec3(2, 4, 6));
        data.vertices = new b3Vec3[] { new b3Vec3(1, 0, 0), new b3Vec3(0, 1, 0), new b3Vec3(0, 0, 1) };
        data.vertexCount = 3;
        data.triangles = new b3MeshTriangle[] { new b3MeshTriangle(0, 1, 2) };
        data.triangleCount = 1;
        data.flags = new byte[] { (byte) (b3_inverseConcaveEdge1 | b3_inverseConcaveEdge3) };
        b3Mesh mesh = new b3Mesh(data, new b3Vec3(-2, 3, 4));
        b3Triangle triangle = b3GetMeshTriangle(mesh, 0);
        assertEquals(0, triangle.i1);
        assertEquals(2, triangle.i2);
        assertEquals(1, triangle.i3);
        assertEquals(b3_concaveEdge1 | b3_concaveEdge3, triangle.flags);

        b3AABB bounds = b3ComputeMeshAABB(data, b3Transform_identity, mesh.scale);
        assertEquals(-4.0f, bounds.lowerBound.x);
        assertEquals(2.0f, bounds.upperBound.x);
        assertEquals(-6.0f, bounds.lowerBound.y);
        assertEquals(12.0f, bounds.upperBound.y);
    }

    @Test
    void genericMeshBuildsSortedBvhMaterialsAndAdjacency() {
        b3MeshDef def = new b3MeshDef();
        def.vertices = new b3Vec3[] { new b3Vec3(0, 0, 0), new b3Vec3(1, 0, 0),
                new b3Vec3(0, 0, 1), new b3Vec3(1, 0, 1) };
        def.vertexCount = 4;
        def.indices = new int[] { 0, 2, 1, 1, 2, 3 };
        def.triangleCount = 2;
        def.materialIndices = new byte[] { 2, 5 };
        def.identifyEdges = true;
        b3MeshData mesh = b3CreateMesh(def, null, 0);
        assertEquals(B3_MESH_VERSION, mesh.version);
        assertEquals(4, mesh.vertexCount);
        assertEquals(2, mesh.triangleCount);
        assertEquals(6, mesh.materialCount);
        assertEquals(1.0f, mesh.surfaceArea);
        assertEquals(0, b3GetHeight(mesh));
        assertEquals(3, mesh.nodes[0].type);
        assertTrue((mesh.flags[0] & b3_allFlatEdges) != 0);
        assertTrue((mesh.flags[1] & b3_allFlatEdges) != 0);
        assertTrue(mesh.hash != 0);
    }

    @Test
    void meshWeldingAndDegenerateDiagnosticsFollowUpstreamRules() {
        b3MeshDef def = new b3MeshDef();
        def.vertices = new b3Vec3[] { new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(0, 0, 1),
                new b3Vec3(0.0001f, 0, 0), new b3Vec3(2, 0, 0) };
        def.vertexCount = 5;
        def.indices = new int[] { 0, 2, 1, 3, 2, 1, 0, 1, 4 };
        def.triangleCount = 3;
        def.weldVertices = true;
        def.weldTolerance = 0.001f;
        int[] degenerates = { -1, -1 };
        b3MeshData mesh = b3CreateMesh(def, degenerates, degenerates.length);
        assertEquals(4, mesh.vertexCount);
        assertEquals(2, mesh.triangleCount);
        assertEquals(1, mesh.degenerateCount);
        assertEquals(2, degenerates[0]);

        b3MeshDef invalid = new b3MeshDef();
        assertEquals(null, b3CreateMesh(invalid, null, 0));
    }

    @Test
    void proceduralMeshBuildersProduceValidExpectedTopology() {
        b3MeshData grid = b3CreateGridMesh(3, 2, 0.5f, 3, true);
        assertEquals(12, grid.vertexCount);
        assertEquals(12, grid.triangleCount);
        assertEquals(3, grid.materialCount);
        b3MeshData wave = b3CreateWaveMesh(3, 2, 0.5f, 0.2f, 0.3f, 0.4f);
        assertEquals(12, wave.triangleCount);
        assertTrue(wave.bounds.upperBound.y > wave.bounds.lowerBound.y);
        assertEquals(40, b3CreateTorusMesh(4, 5, 2, 0.5f).triangleCount);
        assertEquals(12, b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, true).triangleCount);
        assertEquals(12, b3CreateHollowBoxMesh(b3Vec3_zero, b3Vec3_one).triangleCount);
        assertEquals(12, b3CreatePlatformMesh(b3Vec3_zero, 2, 1, 3).triangleCount);
    }

    @Test
    void scaledMeshQueriesCastsOverlapAndMoverUseTheFlattenedBvh() {
        b3Mesh shape = new b3Mesh(b3CreateBoxMesh(b3Vec3_zero, b3Vec3_one, true),
                new b3Vec3(-2.0f, 1.5f, 0.5f));
        b3CastOutput ray = b3RayCastMesh(shape,
                new b3RayCastInput(new b3Vec3(0, 3, 0), new b3Vec3(0, -6, 0), 1));
        assertTrue(ray.hit);
        assertEquals(0.25f, ray.fraction);
        assertEquals(8, ray.triangleIndex);

        b3ShapeCastInput cast = new b3ShapeCastInput();
        cast.proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(0.2f, 3, 0.1f) }, 1, 0.25f);
        cast.translation = new b3Vec3(0, -5, 0);
        cast.maxFraction = 1.0f;
        assertTrue(b3ShapeCastMesh(shape, cast).hit);

        b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(0.2f, 3, 0.1f) }, 1, 0.25f);
        assertTrue(b3OverlapMesh(shape,
                new b3Transform(new b3Vec3(0.2f, 1.45f, 0.1f), b3Quat_identity), proxy));
        assertFalse(b3OverlapMesh(shape,
                new b3Transform(new b3Vec3(0.2f, -4, 0.1f), b3Quat_identity), proxy));

        b3PlaneResult[] planes = new b3PlaneResult[8];
        assertEquals(2, b3CollideMoverAndMesh(planes, planes.length, shape,
                new b3Capsule(new b3Vec3(-0.2f, 1.7f, 0), new b3Vec3(0.2f, 1.7f, 0), 0.3f)));

        int[] calls = { 0 };
        b3QueryMesh(shape, new b3AABB(new b3Vec3(-0.5f, 1.4f, -0.5f), new b3Vec3(0.5f, 1.6f, 0.5f)),
                (b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, Object context) -> {
                    calls[0] += 1;
                    return false;
                }, null);
        assertEquals(1, calls[0]);
    }
}
