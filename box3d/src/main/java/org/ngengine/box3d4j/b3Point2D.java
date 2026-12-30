package org.ngengine.box3d4j;

/**
 * Projected contact point used for hull construction and manifold simplification.
 */
public class b3Point2D {
    public b3Vec2 p = new b3Vec2();
    public float separation;
    public int originalIndex;

    public b3Point2D() {
    }

    public b3Point2D(b3Point2D other) {
        p = other.p.copy();
        separation = other.separation;
        originalIndex = other.originalIndex;
    }

    public b3Point2D copy() {
        return new b3Point2D(this);
    }
}
