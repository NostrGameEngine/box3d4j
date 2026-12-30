package org.ngengine.box3d4j;

/**
 * World-space rigid transform. Mirrors {@code b3WorldTransform}.
 */
public class b3WorldTransform {
    public b3Pos p = new b3Pos();
    public b3Quat q = new b3Quat();

    public b3WorldTransform() {
    }

    public b3WorldTransform(b3Pos p, b3Quat q) {
        this.p = new b3Pos(p);
        this.q = new b3Quat(q);
    }

    public b3WorldTransform(b3WorldTransform other) {
        this(other.p, other.q);
    }

    public b3WorldTransform copy() {
        return new b3WorldTransform(this);
    }
}
