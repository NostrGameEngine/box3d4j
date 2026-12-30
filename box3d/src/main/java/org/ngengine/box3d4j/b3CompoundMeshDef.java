package org.ngengine.box3d4j;

public class b3CompoundMeshDef {
    public b3MeshData meshData;
    public b3Transform transform = B3.b3Transform_identity.copy();
    public b3Vec3 scale = new b3Vec3(1, 1, 1);
    public b3SurfaceMaterial[] materials;
    public int materialCount;
}
