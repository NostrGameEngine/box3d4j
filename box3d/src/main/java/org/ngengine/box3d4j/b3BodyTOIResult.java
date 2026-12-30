package org.ngengine.box3d4j;

/**
 * The earliest mover impact against a body's convex shapes.
 */
public class b3BodyTOIResult {
    public b3Pos point = new b3Pos();
    public b3Vec3 normal = new b3Vec3();
    public float fraction;
    public b3ShapeId shapeId = new b3ShapeId();
}
