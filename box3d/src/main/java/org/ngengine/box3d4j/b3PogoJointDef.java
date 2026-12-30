package org.ngengine.box3d4j;

/**
 * Pogo joint parameters. Initialize with {@link B3#b3DefaultPogoJointDef()}.
 */
public class b3PogoJointDef {
    public b3JointDef base = new b3JointDef();
    public b3Vec3 normal = new b3Vec3(0, 1, 0);
    public float restLength;
    public float hertz;
    public float dampingRatio;
    public float maxTensionForce;
    public float maxCompressionForce;
    public float velocity;
    public float impulse;
}
