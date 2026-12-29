package org.box3d4j;

/**
 * World position. The pinned single-precision build aliases this to {@code b3Vec3}.
 */
public class b3Pos extends b3Vec3 {
    public b3Pos() {
    }

    public b3Pos(float x, float y, float z) {
        super(x, y, z);
    }

    public b3Pos(b3Vec3 other) {
        super(other);
    }

    @Override
    public b3Pos copy() {
        return new b3Pos(this);
    }
}
