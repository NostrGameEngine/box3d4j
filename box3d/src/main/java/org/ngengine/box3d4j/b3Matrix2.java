package org.ngengine.box3d4j;

/**
 * Internal two-by-two column-major matrix used by upstream math tests.
 */
public class b3Matrix2 {
    public b3Vec2 cx = new b3Vec2();
    public b3Vec2 cy = new b3Vec2();

    public b3Matrix2() {
    }

    public b3Matrix2(b3Vec2 cx, b3Vec2 cy) {
        this.cx = new b3Vec2(cx);
        this.cy = new b3Vec2(cy);
    }

    public b3Matrix2(b3Matrix2 other) {
        this(other.cx, other.cy);
    }

    public b3Matrix2 copy() {
        return new b3Matrix2(this);
    }
}
