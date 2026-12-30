package org.ngengine.box3d4j;

/**
 * Rigid transform. Mirrors Box3D's {@code b3Transform}.
 */
public class b3Transform {
    public b3Vec3 p = new b3Vec3();
    public b3Quat q = new b3Quat();

    public b3Transform() {
    }

    public b3Transform(b3Vec3 p, b3Quat q) {
        this.p = new b3Vec3(p);
        this.q = new b3Quat(q);
    }

    public b3Transform(b3Transform other) {
        this(other.p, other.q);
    }

    public b3Transform copy() {
        return new b3Transform(this);
    }
}
