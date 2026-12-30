package org.ngengine.box3d4j;

/**
 * Source samples and quantization range used to build a height field.
 */
public class b3HeightFieldDef {
    public float[] heights;
    public byte[] materialIndices;
    public b3Vec3 scale = new b3Vec3(1.0f, 1.0f, 1.0f);
    public int countX;
    public int countZ;
    public float globalMinimumHeight;
    public float globalMaximumHeight;
    public boolean clockwiseWinding;
}
