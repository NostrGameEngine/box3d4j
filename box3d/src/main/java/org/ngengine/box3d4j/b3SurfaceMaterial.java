package org.ngengine.box3d4j;

/**
 * Per-surface material properties.
 */
public class b3SurfaceMaterial {
    public float friction;
    public float restitution;
    public float rollingResistance;
    public b3Vec3 tangentVelocity = new b3Vec3();
    public long userMaterialId;
    public int customColor;
    /**
     * Explicit native padding. Must be zero.
     */
    public int padding;

    public b3SurfaceMaterial copy() {
        b3SurfaceMaterial result = new b3SurfaceMaterial();
        result.friction = friction;
        result.restitution = restitution;
        result.rollingResistance = rollingResistance;
        result.tangentVelocity = tangentVelocity.copy();
        result.userMaterialId = userMaterialId;
        result.customColor = customColor;
        result.padding = padding;
        return result;
    }
}
