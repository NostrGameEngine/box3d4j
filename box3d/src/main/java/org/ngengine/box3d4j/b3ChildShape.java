package org.ngengine.box3d4j;

public class b3ChildShape {
    public b3Capsule capsule;
    public b3HullData hull;
    public b3Mesh mesh;
    public b3Sphere sphere;
    public b3Transform transform = new b3Transform();
    public int[] materialIndices = new int[B3.B3_MAX_COMPOUND_MESH_MATERIALS];
    public int materialCount;
    public int type;
}
