package org.ngengine.box3d4j;

/**
 * A convex-hull vertex, identified by one outgoing half-edge.
 */
public class b3HullVertex {
    public int edge;

    public b3HullVertex() {
    }

    public b3HullVertex(int edge) {
        this.edge = edge;
    }

    public b3HullVertex(b3HullVertex other) {
        this(other.edge);
    }
}
