package org.ngengine.box3d4j;

/**
 * Geometry-only contact manifold used by the low-level collision functions.
 */
public class b3LocalManifold {
    public b3Vec3 normal = new b3Vec3();
    public b3Vec3 triangleNormal = new b3Vec3();
    public b3LocalManifoldPoint[] points;
    public int pointCount;
    public int triangleIndex;
    public int i1;
    public int i2;
    public int i3;
    public float squaredDistance;
    public int feature;
    public int triangleFlags;

    public b3LocalManifold() {
        this(8);
    }

    public b3LocalManifold(int capacity) {
        if (capacity < 0) {
            throw new IllegalArgumentException("capacity must be non-negative");
        }
        points = new b3LocalManifoldPoint[capacity];
        for (int i = 0; i < capacity; ++i) {
            points[i] = new b3LocalManifoldPoint();
        }
    }
}
