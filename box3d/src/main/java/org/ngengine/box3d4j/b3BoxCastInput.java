package org.ngengine.box3d4j;

/**
 * Input for sweeping an AABB through a dynamic tree.
 */
public class b3BoxCastInput {
    public b3AABB box = new b3AABB();
    public b3Vec3 translation = new b3Vec3();
    public float maxFraction;

    public b3BoxCastInput() {
    }

    public b3BoxCastInput(b3AABB box, b3Vec3 translation, float maxFraction) {
        this.box = box.copy();
        this.translation = translation.copy();
        this.maxFraction = maxFraction;
    }
}
