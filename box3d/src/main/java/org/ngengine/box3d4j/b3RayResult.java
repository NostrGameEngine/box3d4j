package org.ngengine.box3d4j;

public class b3RayResult {
    public b3ShapeId shapeId = new b3ShapeId();
    public b3Pos point = new b3Pos();
    public b3Vec3 normal = new b3Vec3();
    public long userMaterialId;
    public float fraction;
    public int triangleIndex;
    public int childIndex;
    public int nodeVisits;
    public int leafVisits;
    public boolean hit;
}
