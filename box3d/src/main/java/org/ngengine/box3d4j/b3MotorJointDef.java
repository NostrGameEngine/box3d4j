package org.ngengine.box3d4j;

/**
 * Motor joint creation parameters. Initialize with {@link B3#b3DefaultMotorJointDef()}.
 */
public class b3MotorJointDef {
    public b3JointDef base = new b3JointDef();
    public b3Vec3 linearVelocity = new b3Vec3();
    public float maxVelocityForce;
    public b3Vec3 angularVelocity = new b3Vec3();
    public float maxVelocityTorque;
    public float linearHertz;
    public float linearDampingRatio;
    public float maxSpringForce;
    public float angularHertz;
    public float angularDampingRatio;
    public float maxSpringTorque;
}
