package org.ngengine.box3d4j;

/**
 * Shape creation parameters. Initialize with {@link B3#b3DefaultShapeDef()}.
 */
public class b3ShapeDef {
    public String name;
    public Object userData;
    public b3SurfaceMaterial[] materials;
    public int materialCount;
    public b3SurfaceMaterial baseMaterial = new b3SurfaceMaterial();
    public float density;
    public float explosionScale;
    public b3Filter filter = new b3Filter();
    public boolean enableCustomFiltering;
    public boolean isSensor;
    public boolean enableSensorEvents;
    public boolean enableContactEvents;
    public boolean enableHitEvents;
    public boolean enablePreSolveEvents;
    public boolean invokeContactCreation;
    public boolean updateBodyMass;
    public boolean enableSpeculativeContact;
    public int internalValue;
}
