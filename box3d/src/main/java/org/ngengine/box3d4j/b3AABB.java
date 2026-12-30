package org.ngengine.box3d4j;

/**
 * Axis-aligned bounding box. Mirrors Box3D's {@code b3AABB}.
 */
public class b3AABB {
    public b3Vec3 lowerBound = new b3Vec3();
    public b3Vec3 upperBound = new b3Vec3();

    public b3AABB() {
    }

    public b3AABB(b3Vec3 lowerBound, b3Vec3 upperBound) {
        this.lowerBound = new b3Vec3(lowerBound);
        this.upperBound = new b3Vec3(upperBound);
    }

    public b3AABB(b3AABB other) {
        this(other.lowerBound, other.upperBound);
    }

    public b3AABB copy() {
        return new b3AABB(this);
    }
}
