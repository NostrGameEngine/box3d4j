package org.ngengine.box3d4j;

/**
 * World-space contact manifold with up to four solver points.
 */
public class b3Manifold {
    public b3ManifoldPoint[] points = new b3ManifoldPoint[B3.B3_MAX_MANIFOLD_POINTS];
    public b3Vec3 normal = new b3Vec3();
    public float twistImpulse;
    public b3Vec3 frictionImpulse = new b3Vec3();
    public b3Vec3 rollingImpulse = new b3Vec3();
    public int pointCount;

    public b3Manifold() {
        for (int i = 0; i < points.length; ++i) {
            points[i] = new b3ManifoldPoint();
        }
    }
}
