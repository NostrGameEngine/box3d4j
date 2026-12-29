package org.box3d4j;

/**
 * Input for continuous collision time-of-impact computation.
 */
public class b3TOIInput {
    public b3ShapeProxy proxyA;
    public b3ShapeProxy proxyB;
    public b3Sweep sweepA = new b3Sweep();
    public b3Sweep sweepB = new b3Sweep();
    public float maxFraction;

    /**
     * Target the full sum of the proxy radii at impact, subject to the linear slop minimum.
     * The default subtracts one linear slop before applying that minimum.
     */
    public boolean useFullTOIRadius;
}
