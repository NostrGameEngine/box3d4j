package org.ngengine.box3d4j;

/**
 * Center-of-mass pose sweep used by continuous collision detection.
 */
public class b3Sweep {
    public b3Vec3 localCenter = new b3Vec3();
    public b3Vec3 c1 = new b3Vec3();
    public b3Vec3 c2 = new b3Vec3();
    public b3Quat q1 = B3.b3Quat_identity.copy();
    public b3Quat q2 = B3.b3Quat_identity.copy();

    public b3Sweep() {
    }

    public b3Sweep(b3Sweep other) {
        localCenter = other.localCenter.copy();
        c1 = other.c1.copy();
        c2 = other.c2.copy();
        q1 = other.q1.copy();
        q2 = other.q2.copy();
    }

    public b3Sweep copy() {
        return new b3Sweep(this);
    }
}
