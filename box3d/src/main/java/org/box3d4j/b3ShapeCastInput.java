package org.box3d4j;

/**
 * Generic moving convex proxy input.
 */
public class b3ShapeCastInput {
    public b3ShapeProxy proxy;
    public b3Vec3 translation = new b3Vec3();
    public float maxFraction;
    public boolean canEncroach;
}
