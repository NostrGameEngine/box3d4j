package org.ngengine.box3d4j;

/**
 * Distance joint creation parameters. Initialize with {@link B3#b3DefaultDistanceJointDef()}.
 */
public class b3DistanceJointDef {
    public b3JointDef base = new b3JointDef();
    public float length;
    public boolean enableSpring;
    public float lowerSpringForce;
    public float upperSpringForce;
    public float hertz;
    public float dampingRatio;
    public boolean enableLimit;
    public float minLength;
    public float maxLength;
    public boolean enableMotor;
    public float maxMotorForce;
    public float motorSpeed;
}
