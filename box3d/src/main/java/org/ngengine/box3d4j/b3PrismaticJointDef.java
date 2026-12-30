package org.ngengine.box3d4j;

/**
 * Prismatic joint creation parameters. Initialize with {@link B3#b3DefaultPrismaticJointDef()}.
 */
public class b3PrismaticJointDef {
    public b3JointDef base = new b3JointDef();
    public boolean enableSpring;
    public float hertz;
    public float dampingRatio;
    public float targetTranslation;
    public boolean enableLimit;
    public float lowerTranslation;
    public float upperTranslation;
    public boolean enableMotor;
    public float maxMotorForce;
    public float motorSpeed;
}
