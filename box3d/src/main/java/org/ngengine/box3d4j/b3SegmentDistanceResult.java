package org.ngengine.box3d4j;

/**
 * Closest points between two segments or infinite lines.
 */
public class b3SegmentDistanceResult {
    public b3Vec3 point1 = new b3Vec3();
    public float fraction1;
    public b3Vec3 point2 = new b3Vec3();
    public float fraction2;
}
