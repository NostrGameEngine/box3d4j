package org.box3d4j;

/**
 * Per-axis linear and angular motion locks.
 */
public class b3MotionLocks {
    public boolean linearX;
    public boolean linearY;
    public boolean linearZ;
    public boolean angularX;
    public boolean angularY;
    public boolean angularZ;

    public b3MotionLocks copy() {
        b3MotionLocks result = new b3MotionLocks();
        result.linearX = linearX;
        result.linearY = linearY;
        result.linearZ = linearZ;
        result.angularX = angularX;
        result.angularY = angularY;
        result.angularZ = angularZ;
        return result;
    }
}
