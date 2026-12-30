package org.ngengine.box3d4j;

/**
 * Wheel joint creation parameters. Initialize with {@link B3#b3DefaultWheelJointDef()}.
 */
public class b3WheelJointDef {
    public b3JointDef base = new b3JointDef();
    public boolean enableSuspensionSpring;
    public float suspensionHertz;
    public float suspensionDampingRatio;
    public boolean enableSuspensionLimit;
    public float lowerSuspensionLimit;
    public float upperSuspensionLimit;
    public boolean enableSpinMotor;
    public float maxSpinTorque;
    public float spinSpeed;
    public boolean enableSteering;
    public float steeringHertz;
    public float steeringDampingRatio;
    public float targetSteeringAngle;
    public float maxSteeringTorque;
    public boolean enableSteeringLimit;
    public float lowerSteeringLimit;
    public float upperSteeringLimit;
}
