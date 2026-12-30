package org.ngengine.box3d4j;

/**
 * Flattened mesh BVH node. A leaf has {@code type == 3}.
 */
public class b3MeshNode {
    public b3Vec3 lowerBound = new b3Vec3();
    /**
     * Raw packed C union value; kept in sync by Box3D constructors and loaders.
     */
    public int data;
    public int axis;
    public int childOffset;
    public int type;
    public int triangleCount;
    public b3Vec3 upperBound = new b3Vec3();
    public int triangleOffset;

    public boolean isLeaf() {
        return type == 3;
    }
}
