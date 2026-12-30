package org.ngengine.box3d4j;

/**
 * Tagged shape value supplied to debug-shape creation callbacks.
 */
public class b3DebugShape {
    public b3ShapeId shapeId = new b3ShapeId();
    public int type;
    public b3Capsule capsule;
    public b3CompoundData compound;
    public b3HeightFieldData heightField;
    public b3HullData hull;
    public b3Mesh mesh;
    public b3Sphere sphere;
    /**
     * Convenience view of the active tagged-union member.
     */
    public Object shape;

    public void setShape(int shapeType, Object value) {
        type = shapeType;
        shape = value;
        capsule = shapeType == B3.b3_capsuleShape ? (b3Capsule) value : null;
        compound = shapeType == B3.b3_compoundShape ? (b3CompoundData) value : null;
        heightField = shapeType == B3.b3_heightShape ? (b3HeightFieldData) value : null;
        hull = shapeType == B3.b3_hullShape ? (b3HullData) value : null;
        mesh = shapeType == B3.b3_meshShape ? (b3Mesh) value : null;
        sphere = shapeType == B3.b3_sphereShape ? (b3Sphere) value : null;
    }
}
