package org.ngengine.box3d4j;

/**
 * Input for {@link B3#b3ShapeDistance}.
 */
public class b3DistanceInput {
    public b3ShapeProxy proxyA;
    public b3ShapeProxy proxyB;
    public b3Transform transform = B3.b3Transform_identity.copy();
    public boolean useRadii;
}
