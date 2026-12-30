package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldCompressedHeights;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldFlags;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldMaterialIndices;
import static org.ngengine.box3d4j.B3.b3GetHullEdges;
import static org.ngengine.box3d4j.B3.b3GetHullFaces;
import static org.ngengine.box3d4j.B3.b3GetHullPlanes;
import static org.ngengine.box3d4j.B3.b3GetHullPoints;
import static org.ngengine.box3d4j.B3.b3GetHullVertices;
import static org.ngengine.box3d4j.B3.b3GetMeshFlags;
import static org.ngengine.box3d4j.B3.b3GetMeshMaterialIndices;
import static org.ngengine.box3d4j.B3.b3GetMeshNodes;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangles;
import static org.ngengine.box3d4j.B3.b3GetMeshVertices;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.junit.jupiter.api.Assertions.assertSame;

import org.junit.jupiter.api.Test;

final class GeometryAccessorTest {
    @Test
    void tailArrayAccessorsExposeTheOwnedJavaStorage() {
        b3BoxHull box = b3MakeBoxHull(1.0f, 2.0f, 3.0f);
        assertSame(box.base.vertices, b3GetHullVertices(box.base));
        assertSame(box.base.points, b3GetHullPoints(box.base));
        assertSame(box.base.edges, b3GetHullEdges(box.base));
        assertSame(box.base.faces, b3GetHullFaces(box.base));
        assertSame(box.base.planes, b3GetHullPlanes(box.base));

        b3MeshData mesh = b3CreateGridMesh(2, 2, 1.0f, 1, true);
        b3HeightFieldData heightField = b3CreateGrid(2, 2, new b3Vec3(1.0f, 1.0f, 1.0f), false);
        try {
            assertSame(mesh.nodes, b3GetMeshNodes(mesh));
            assertSame(mesh.vertices, b3GetMeshVertices(mesh));
            assertSame(mesh.triangles, b3GetMeshTriangles(mesh));
            assertSame(mesh.materialIndices, b3GetMeshMaterialIndices(mesh));
            assertSame(mesh.flags, b3GetMeshFlags(mesh));
            assertSame(heightField.compressedHeights, b3GetHeightFieldCompressedHeights(heightField));
            assertSame(heightField.materialIndices, b3GetHeightFieldMaterialIndices(heightField));
            assertSame(heightField.flags, b3GetHeightFieldFlags(heightField));
        } finally {
            b3DestroyMesh(mesh);
            b3DestroyHeightField(heightField);
        }
    }
}
