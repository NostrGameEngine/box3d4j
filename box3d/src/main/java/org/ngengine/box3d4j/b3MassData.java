package org.ngengine.box3d4j;

/**
 * Shape mass, center of mass, and central inertia tensor.
 */
public class b3MassData {
    public float mass;
    public b3Vec3 center = new b3Vec3();
    public b3Matrix3 inertia = new b3Matrix3();
}
