package org.ngengine.box3d4j;

/**
 * Two-dimensional vector. Mirrors Box3D's {@code b3Vec2}.
 */
public class b3Vec2 {
    public float x;
    public float y;

    public b3Vec2() {
    }

    public b3Vec2(float x, float y) {
        this.x = x;
        this.y = y;
    }

    public b3Vec2(b3Vec2 other) {
        this(other.x, other.y);
    }

    public b3Vec2 set(float x, float y) {
        this.x = x;
        this.y = y;
        return this;
    }

    public b3Vec2 set(b3Vec2 other) {
        return set(other.x, other.y);
    }

    public b3Vec2 copy() {
        return new b3Vec2(this);
    }
}
