package org.ngengine.box3d4j;

/**
 * Three-by-three column-major matrix. Mirrors Box3D's {@code b3Matrix3}.
 */
public class b3Matrix3 {
    public b3Vec3 cx = new b3Vec3();
    public b3Vec3 cy = new b3Vec3();
    public b3Vec3 cz = new b3Vec3();

    public b3Matrix3() {
    }

    public b3Matrix3(b3Vec3 cx, b3Vec3 cy, b3Vec3 cz) {
        this.cx = new b3Vec3(cx);
        this.cy = new b3Vec3(cy);
        this.cz = new b3Vec3(cz);
    }

    public b3Matrix3(b3Matrix3 other) {
        this(other.cx, other.cy, other.cz);
    }

    public b3Matrix3 copy() {
        return new b3Matrix3(this);
    }
}
