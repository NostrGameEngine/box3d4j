package org.ngengine.box3d4j;

/**
 * World-space ray or shape cast result.
 */
public class b3WorldCastOutput {
    public b3Vec3 normal = new b3Vec3();
    public b3Pos point = new b3Pos();
    public float fraction;
    public int iterations;
    public int triangleIndex;
    public int childIndex;
    public int materialIndex;
    public boolean hit;
}
