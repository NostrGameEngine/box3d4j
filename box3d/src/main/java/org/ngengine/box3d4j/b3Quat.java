package org.ngengine.box3d4j;

/**
 * Quaternion. Mirrors Box3D's vector/scalar {@code b3Quat}.
 */
public class b3Quat {
    public b3Vec3 v = new b3Vec3();
    public float s;

    public b3Quat() {
    }

    public b3Quat(b3Vec3 v, float s) {
        this.v = new b3Vec3(v);
        this.s = s;
    }

    public b3Quat(float x, float y, float z, float s) {
        this(new b3Vec3(x, y, z), s);
    }

    public b3Quat(b3Quat other) {
        this(other.v, other.s);
    }

    public b3Quat copy() {
        return new b3Quat(this);
    }
}
