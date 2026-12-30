package org.ngengine.box3d4j;

/**
 * Solver-facing contact point.
 */
public class b3ManifoldPoint {
    public b3Vec3 anchorA = new b3Vec3();
    public b3Vec3 anchorB = new b3Vec3();
    public float separation;
    public float baseSeparation;
    public float normalImpulse;
    public float totalNormalImpulse;
    public float normalVelocity;
    public int featureId;
    public int triangleIndex;
    public int triangleFeature;
    public int meshFlags;
    public boolean persisted;
}
