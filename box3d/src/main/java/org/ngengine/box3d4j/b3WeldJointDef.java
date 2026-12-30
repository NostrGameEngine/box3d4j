package org.ngengine.box3d4j;

/**
 * Weld joint creation parameters. Initialize with {@link B3#b3DefaultWeldJointDef()}.
 */
public class b3WeldJointDef {
    public b3JointDef base = new b3JointDef();
    public float linearHertz;
    public float angularHertz;
    public float linearDampingRatio;
    public float angularDampingRatio;
}
