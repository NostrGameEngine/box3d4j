package org.ngengine.box3d4j;

/**
 * Revolute joint creation parameters. Initialize with {@link B3#b3DefaultRevoluteJointDef()}.
 */
public class b3RevoluteJointDef {
    public b3JointDef base = new b3JointDef();
    public float targetAngle;
    public boolean enableSpring;
    public float hertz;
    public float dampingRatio;
    public float maxSpringTorque = Float.MAX_VALUE;
    public boolean enableLimit;
    public float lowerAngle;
    public float upperAngle;
    public boolean enableMotor;
    public float maxMotorTorque;
    public float motorSpeed;
}
