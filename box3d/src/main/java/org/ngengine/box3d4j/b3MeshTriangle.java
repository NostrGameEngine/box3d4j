package org.ngengine.box3d4j;

/**
 * Three vertex indices for a mesh triangle.
 */
public class b3MeshTriangle {
    public int index1;
    public int index2;
    public int index3;

    public b3MeshTriangle() {
    }

    public b3MeshTriangle(int index1, int index2, int index3) {
        this.index1 = index1;
        this.index2 = index2;
        this.index3 = index3;
    }
}
