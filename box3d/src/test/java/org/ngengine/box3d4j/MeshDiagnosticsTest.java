package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import org.junit.jupiter.api.Test;

final class MeshDiagnosticsTest {
    @Test
    void capacityOneReportsTheFirstDistinctIndexDegenerateTriangle() {
        b3MeshDef definition = new b3MeshDef();
        definition.vertices = new b3Vec3[] { new b3Vec3(), new b3Vec3(1, 0, 0),
                new b3Vec3(2, 0, 0), new b3Vec3(0, 0, 1), new b3Vec3(3, 0, 0) };
        definition.vertexCount = 5;
        definition.indices = new int[] { 0, 0, 1, 0, 1, 2, 0, 3, 1, 1, 2, 4 };
        definition.triangleCount = 4;
        int[] diagnostics = { -1, 123 };
        b3MeshData mesh = b3CreateMesh(definition, diagnostics, 1);
        assertNotNull(mesh);
        try {
            assertEquals(2, mesh.degenerateCount);
            assertEquals(1, diagnostics[0]);
            assertEquals(123, diagnostics[1]);
        } finally {
            b3DestroyMesh(mesh);
        }
    }
}
