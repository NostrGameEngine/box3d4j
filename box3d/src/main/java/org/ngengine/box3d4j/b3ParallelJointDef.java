package org.ngengine.box3d4j;

/**
 * Parallel joint creation parameters. Initialize with {@link B3#b3DefaultParallelJointDef()}.
 */
public class b3ParallelJointDef {
    public b3JointDef base = new b3JointDef();
    public float hertz;
    public float dampingRatio;
    public float maxTorque;
}
