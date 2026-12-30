package org.ngengine.box3d4j;

/**
 * Solid sphere primitive.
 */
public class b3Sphere {
    public b3Vec3 center = new b3Vec3();
    public float radius;

    public b3Sphere() {
    }

    public b3Sphere(b3Vec3 center, float radius) {
        this.center = new b3Vec3(center);
        this.radius = radius;
    }
}
