package org.box3d4j;

/**
 * Spherical joint creation parameters. Initialize with {@link B3#b3DefaultSphericalJointDef()}.
 */
public class b3SphericalJointDef {
    public b3JointDef base = new b3JointDef();
    public boolean enableSpring;
    public float hertz;
    public float dampingRatio;
    public b3Quat targetRotation = new b3Quat();
    public boolean enableConeLimit;
    public float coneAngle;
    public boolean enableTwistLimit;
    public float lowerTwistAngle;
    public float upperTwistAngle;
    public boolean enableMotor;
    public float maxMotorTorque;

    /**
     * Interpret motor velocity in joint frame A on every substep. The default uses world
     * coordinates for compatibility with Box3D recording 6.9, which cannot store this option.
     */
    public boolean motorInFrameA;
    public b3Vec3 motorVelocity = new b3Vec3();
}
