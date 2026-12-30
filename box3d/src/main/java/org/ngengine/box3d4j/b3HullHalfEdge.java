package org.ngengine.box3d4j;

/**
 * Half-edge topology for a convex hull. Indices retain the upstream uint8 range.
 */
public class b3HullHalfEdge {
    public int next;
    public int twin;
    public int origin;
    public int face;

    public b3HullHalfEdge() {
    }

    public b3HullHalfEdge(int next, int twin, int origin, int face) {
        this.next = next;
        this.twin = twin;
        this.origin = origin;
        this.face = face;
    }

    public b3HullHalfEdge(b3HullHalfEdge other) {
        this(other.next, other.twin, other.origin, other.face);
    }
}
