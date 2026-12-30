package org.ngengine.box3d4j;

/**
 * Closest point and Voronoi feature on a triangle.
 */
public class b3TrianglePoint {
    public b3Vec3 point = new b3Vec3();
    public int feature;

    public b3TrianglePoint() {
    }

    public b3TrianglePoint(b3Vec3 point, int feature) {
        this.point = point.copy();
        this.feature = feature;
    }
}
