package org.box3d4j;

/**
 * Contact point expressed in shape A's local frame.
 */
public class b3LocalManifoldPoint {
    public b3Vec3 point = new b3Vec3();
    public float separation;
    public b3FeaturePair pair = new b3FeaturePair();
    public int triangleIndex;

    public b3LocalManifoldPoint() {
    }

    public b3LocalManifoldPoint(b3LocalManifoldPoint other) {
        point = other.point.copy();
        separation = other.separation;
        pair = new b3FeaturePair(other.pair);
        triangleIndex = other.triangleIndex;
    }
}
