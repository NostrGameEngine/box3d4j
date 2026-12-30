package org.ngengine.box3d4j;

/**
 * Tire contact and suspension parameters. Initialize with {@link B3#b3DefaultTireJointDef()}.
 */
public class b3TireJointDef {
    public b3JointDef base = new b3JointDef();
    public b3Vec3 normal = new b3Vec3(0, 1, 0);
    public float radius;
    public float halfWidth;
    public float maxSuspensionLength;
    public float restLength;
    public float suspensionHertz;
    public float suspensionDampingRatio;
    public float bumpDampingRatio;
    public float maxSuspensionForce;
    public float bumpStopHertz;
    public float bumpStopDampingRatio;
    public float lateralFriction;
    public float rollingFriction;
    public float rollingResistance;
    public float brakeForce;
    public float tireForceHeight;
    public float suspensionImpulse;
    public float stopImpulse;
    public float lateralImpulse;
    public float rollingImpulse;
}
