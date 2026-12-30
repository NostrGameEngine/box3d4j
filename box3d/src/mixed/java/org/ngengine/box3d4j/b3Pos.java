package org.ngengine.box3d4j;

/**
 * Global coordinates for a large world. Displacements stay in single precision.
 */
public class b3Pos {
    static final boolean DOUBLE_PRECISION = true;

    public double x;
    public double y;
    public double z;

    public b3Pos() {
    }

    public b3Pos(double x, double y, double z) {
        set(x, y, z);
    }

    public b3Pos(b3Vec3 v) {
        this(v.x, v.y, v.z);
    }

    public b3Pos(b3Pos p) {
        this(p.x, p.y, p.z);
    }

    public b3Pos set(double x, double y, double z) {
        this.x = x;
        this.y = y;
        this.z = z;
        return this;
    }

    public b3Pos set(b3Pos p) {
        return set(p.x, p.y, p.z);
    }

    public b3Pos set(b3Vec3 v) {
        return set(v.x, v.y, v.z);
    }

    public b3Pos copy() {
        return new b3Pos(this);
    }
}
