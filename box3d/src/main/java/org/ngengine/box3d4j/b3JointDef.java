package org.ngengine.box3d4j;

/**
 * Base joint creation parameters. Initialize a concrete definition with a {@code b3Default...JointDef}
 * function.
 */
public class b3JointDef {
    public Object userData;
    public b3BodyId bodyIdA = new b3BodyId();
    public b3BodyId bodyIdB = new b3BodyId();
    public b3Transform localFrameA = new b3Transform();
    public b3Transform localFrameB = new b3Transform();
    public float forceThreshold;
    public float torqueThreshold;
    public float constraintHertz;
    public float constraintDampingRatio;
    public float drawScale;
    public boolean collideConnected;
    public int internalValue;
}
