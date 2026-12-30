package org.ngengine.box3d4j;

public class b3CompoundMesh {
    public int materialCount;
    public b3MeshData meshData;
    public b3Transform transform = new b3Transform();
    public b3Vec3 scale = new b3Vec3();
    public int[] materialIndices = new int[B3.B3_MAX_COMPOUND_MESH_MATERIALS];
}
