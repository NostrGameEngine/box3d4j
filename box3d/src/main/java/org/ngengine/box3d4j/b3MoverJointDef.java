package org.ngengine.box3d4j;

/**
 * Mover joint parameters. Initialize with {@link B3#b3DefaultMoverJointDef()}.
 */
public class b3MoverJointDef {
    public b3JointDef base = new b3JointDef();
    public b3Vec3 linearVelocity = new b3Vec3();
    public float maxForce;
}
