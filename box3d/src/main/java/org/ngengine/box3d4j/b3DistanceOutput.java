package org.ngengine.box3d4j;

/**
 * GJK closest-point output in shape A's frame.
 */
public class b3DistanceOutput {
    public b3Vec3 pointA = new b3Vec3();
    public b3Vec3 pointB = new b3Vec3();
    public b3Vec3 normal = new b3Vec3();
    public float distance;
    public int iterations;
    public int simplexCount;
}
