package org.ngengine.box3d4j;

/**
 * Cached separating-axis feature for convex hull collision.
 */
public class b3SATCache {
    public float separation;
    public int type;
    public int indexA;
    public int indexB;
    public int hit;

    public b3SATCache() {
    }

    public b3SATCache(b3SATCache other) {
        separation = other.separation;
        type = other.type;
        indexA = other.indexA;
        indexB = other.indexB;
        hit = other.hit;
    }

    public void clear() {
        separation = 0.0f;
        type = 0;
        indexA = 0;
        indexB = 0;
        hit = 0;
    }
}
