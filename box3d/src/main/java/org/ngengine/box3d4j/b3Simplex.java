package org.ngengine.box3d4j;

/**
 * Four-vertex simplex used by 3D GJK.
 */
public class b3Simplex {
    public b3SimplexVertex[] vertices;
    public int count;

    public b3Simplex() {
        vertices = createVertices();
    }

    public b3Simplex(b3Simplex other) {
        vertices = new b3SimplexVertex[4];
        count = other.count;
        for (int i = 0; i < 4; ++i) {
            vertices[i] = other.vertices[i].copy();
        }
    }

    public b3Simplex copy() {
        return new b3Simplex(this);
    }

    private static b3SimplexVertex[] createVertices() {
        b3SimplexVertex[] values = new b3SimplexVertex[4];
        for (int i = 0; i < values.length; ++i) {
            values[i] = new b3SimplexVertex();
        }
        return values;
    }
}
