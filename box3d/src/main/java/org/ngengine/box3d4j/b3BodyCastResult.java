package org.ngengine.box3d4j;

/**
 * Closest hit returned by a body-local ray or shape cast.
 */
public class b3BodyCastResult {
    public b3ShapeId shapeId = new b3ShapeId();
    public b3Pos point = new b3Pos();
    public b3Vec3 normal = new b3Vec3();
    public float fraction;
    public int triangleIndex;
    public long userMaterialId;
    public int iterations;
    public boolean hit;
}
