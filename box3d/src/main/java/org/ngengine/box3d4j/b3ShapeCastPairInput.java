package org.ngengine.box3d4j;

/**
 * Relative-frame input for casting convex proxy B against fixed proxy A.
 */
public class b3ShapeCastPairInput {
    public b3ShapeProxy proxyA;
    public b3ShapeProxy proxyB;
    public b3Transform transform = B3.b3Transform_identity.copy();
    public b3Vec3 translationB = new b3Vec3();
    public float maxFraction;
    public boolean canEncroach;
}
