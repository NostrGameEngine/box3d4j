package org.ngengine.box3d4j;

/**
 * Plane represented by {@code dot(normal, point) - offset}.
 */
public class b3Plane {
    public b3Vec3 normal = new b3Vec3();
    public float offset;

    public b3Plane() {
    }

    public b3Plane(b3Vec3 normal, float offset) {
        this.normal = new b3Vec3(normal);
        this.offset = offset;
    }

    public b3Plane(b3Plane other) {
        this(other.normal, other.offset);
    }

    public b3Plane copy() {
        return new b3Plane(this);
    }
}
