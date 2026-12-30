package org.ngengine.box3d4j;

/**
 * One result of a spatial query recorded during replay.
 */
public class b3RecQueryHit {
    public b3ShapeId shape = new b3ShapeId();
    public b3Pos point = new b3Pos();
    public b3Vec3 normal = new b3Vec3();
    public float fraction;
}
