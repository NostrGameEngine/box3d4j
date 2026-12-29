package org.box3d4j;

/**
 * Body creation parameters. Initialize with {@link B3#b3DefaultBodyDef()}.
 */
public class b3BodyDef {
    public int type;
    public b3Pos position = new b3Pos();
    public b3Quat rotation = new b3Quat();
    public b3Vec3 linearVelocity = new b3Vec3();
    public b3Vec3 angularVelocity = new b3Vec3();
    public float linearDamping;
    public float angularDamping;
    public float gravityScale;
    public float sleepThreshold;
    /**
     * Fraction of minimum extent a body may move before continuous collision detection is used.
     * Must be finite and non-negative.
     */
    public float safetyFactor;
    public String name;
    public Object userData;
    public b3MotionLocks motionLocks = new b3MotionLocks();
    /**
     * Locks all angular axes at creation, overriding any initial angular velocity.
     * Linear locks in motionLocks remain independent.
     */
    public boolean fixedRotation;
    public boolean enableSleep;
    public boolean isAwake;
    public boolean isBullet;
    public boolean isEnabled;
    public boolean allowFastRotation;
    public boolean enableContactRecycling;
    public int internalValue;
}
