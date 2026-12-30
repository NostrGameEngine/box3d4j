package org.ngengine.box3d4j;

/**
 * Low-level ray-cast or shape-cast result.
 */
public class b3CastOutput {
    public b3Vec3 normal = new b3Vec3();
    public b3Vec3 point = new b3Vec3();
    public float fraction;
    public int iterations;
    public int triangleIndex;
    public int childIndex;
    public int materialIndex;
    public boolean hit;
}
