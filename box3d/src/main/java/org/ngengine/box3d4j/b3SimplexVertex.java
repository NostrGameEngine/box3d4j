package org.ngengine.box3d4j;

/**
 * One Minkowski-difference support vertex.
 */
public class b3SimplexVertex {
    public b3Vec3 wA;
    public b3Vec3 wB;
    public b3Vec3 w;
    public float a;
    public int indexA;
    public int indexB;

    public b3SimplexVertex() {
        wA = new b3Vec3();
        wB = new b3Vec3();
        w = new b3Vec3();
    }

    public b3SimplexVertex(b3SimplexVertex other) {
        wA = other.wA.copy();
        wB = other.wB.copy();
        w = other.w.copy();
        a = other.a;
        indexA = other.indexA;
        indexB = other.indexB;
    }

    public b3SimplexVertex copy() {
        return new b3SimplexVertex(this);
    }
}
