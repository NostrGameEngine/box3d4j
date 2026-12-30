package org.ngengine.box3d4j;

/**
 * Convex point-cloud proxy used by GJK and shape casting.
 */
public class b3ShapeProxy {
    public b3Vec3[] points;
    public int count;
    public float radius;

    public b3ShapeProxy() {
    }

    public b3ShapeProxy(b3Vec3[] points, int count, float radius) {
        if (points == null || count <= 0 || count > points.length || count > B3.B3_MAX_SHAPE_CAST_POINTS) {
            throw new IllegalArgumentException("invalid proxy point count");
        }
        this.points = points;
        this.count = count;
        this.radius = radius;
    }
}
