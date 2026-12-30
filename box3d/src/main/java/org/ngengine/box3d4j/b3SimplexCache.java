package org.ngengine.box3d4j;

/**
 * Warm-start cache for GJK.
 */
public class b3SimplexCache {
    public float metric;
    public int count;
    public int[] indexA = new int[4];
    public int[] indexB = new int[4];
}
