package org.ngengine.box3d4j;

/**
 * Selects constrained translation axes in frame A and optional alignment of the two Z axes.
 */
public class b3MotionLockJointDef {
    public b3JointDef base = new b3JointDef();
    public boolean lockLinearX;
    public boolean lockLinearY;
    public boolean lockLinearZ;
    public boolean lockAngularXY;
}
