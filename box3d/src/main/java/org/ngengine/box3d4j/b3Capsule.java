package org.ngengine.box3d4j;

/**
 * Solid capsule primitive.
 */
public class b3Capsule {
    public b3Vec3 center1 = new b3Vec3();
    public b3Vec3 center2 = new b3Vec3();
    public float radius;

    public b3Capsule() {
    }

    public b3Capsule(b3Vec3 center1, b3Vec3 center2, float radius) {
        this.center1 = new b3Vec3(center1);
        this.center2 = new b3Vec3(center2);
        this.radius = radius;
    }
}
