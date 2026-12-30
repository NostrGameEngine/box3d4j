package org.ngengine.box3d4j;

public class b3CompoundHullDef {
    public b3HullData hull;
    public b3Transform transform = B3.b3Transform_identity.copy();
    public b3SurfaceMaterial material = B3.b3DefaultSurfaceMaterial();
}
