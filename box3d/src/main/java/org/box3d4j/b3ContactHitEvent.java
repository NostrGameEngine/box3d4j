package org.box3d4j;

public class b3ContactHitEvent {
    public b3ShapeId shapeIdA;
    public b3ShapeId shapeIdB;
    public b3ContactId contactId;
    public b3Pos point = new b3Pos();
    public b3Vec3 normal = new b3Vec3();
    public float approachSpeed;
    public long userMaterialIdA;
    public long userMaterialIdB;
}
