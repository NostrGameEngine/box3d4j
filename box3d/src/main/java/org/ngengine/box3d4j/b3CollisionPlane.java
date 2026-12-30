package org.ngengine.box3d4j;

/**
 * Collision plane consumed and updated by {@link B3#b3SolvePlanes}.
 */
public class b3CollisionPlane {
    public b3Plane plane = new b3Plane();
    public float pushLimit;
    public float push;
    public boolean clipVelocity;

    public b3CollisionPlane() {
    }

    public b3CollisionPlane(b3Plane plane, float pushLimit, boolean clipVelocity) {
        this.plane = plane.copy();
        this.pushLimit = pushLimit;
        this.clipVelocity = clipVelocity;
    }
}
