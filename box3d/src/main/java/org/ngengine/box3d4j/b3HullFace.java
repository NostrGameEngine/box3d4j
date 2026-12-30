package org.ngengine.box3d4j;

/**
 * A convex-hull face, represented by an arbitrary half-edge on its boundary.
 */
public class b3HullFace {
    public int edge;

    public b3HullFace() {
    }

    public b3HullFace(int edge) {
        this.edge = edge;
    }

    public b3HullFace(b3HullFace other) {
        this(other.edge);
    }
}
