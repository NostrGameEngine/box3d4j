package org.ngengine.box3d4j;

/**
 * Low-level local-space ray cast input.
 */
public class b3RayCastInput {
    public b3Vec3 origin = new b3Vec3();
    public b3Vec3 translation = new b3Vec3();
    public float maxFraction;

    public b3RayCastInput() {
    }

    public b3RayCastInput(b3Vec3 origin, b3Vec3 translation, float maxFraction) {
        this.origin = new b3Vec3(origin);
        this.translation = new b3Vec3(translation);
        this.maxFraction = maxFraction;
    }
}
