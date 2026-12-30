package org.ngengine.box3d4j;

/**
 * Outward collision plane and closest point on a shape.
 */
public class b3PlaneResult {
    public b3Plane plane = new b3Plane();
    public b3Vec3 point = new b3Vec3();
    public int triangleIndex;
    public int childIndex;
    public int materialIndex;
}
