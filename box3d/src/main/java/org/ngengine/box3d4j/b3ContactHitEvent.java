package org.ngengine.box3d4j;

/**
 * Impact data with independent copies of both bodies' velocities at the start of the step.
 * Static bodies have zero velocity.
 */
public class b3ContactHitEvent {
    public b3Vec3 linearVelocityA = new b3Vec3();
    public b3Vec3 angularVelocityA = new b3Vec3();
    public b3Vec3 linearVelocityB = new b3Vec3();
    public b3Vec3 angularVelocityB = new b3Vec3();
    public b3ShapeId shapeIdA;
    public b3ShapeId shapeIdB;
    public b3ContactId contactId;
    public b3Pos point = new b3Pos();
    public b3Vec3 normal = new b3Vec3();
    public float approachSpeed;
    public long userMaterialIdA;
    public long userMaterialIdB;
}
