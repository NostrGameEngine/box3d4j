package org.ngengine.box3d4j;

/**
 * Single-precision world position backed by {@code b3Vec3}.
 */
public class b3Pos extends b3Vec3 {
    static final boolean DOUBLE_PRECISION = false;

    public b3Pos() {
    }

    public b3Pos(float x, float y, float z) {
        super(x, y, z);
    }

    // Shared snapshot and recording readers decode full-width coordinates in the mixed build.
    b3Pos(double x, double y, double z) {
        this((float) x, (float) y, (float) z);
    }

    public b3Pos(b3Vec3 other) {
        super(other);
    }

    @Override
    public b3Pos copy() {
        return new b3Pos(this);
    }
}
