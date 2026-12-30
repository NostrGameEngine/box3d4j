package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * Input data for reusable triangle-mesh creation.
 */
public class b3MeshDef {
    public b3Vec3[] vertices;
    /**
     * Optional interleaved vertex records, beginning at the buffer's current
     * position and using its byte order. Each record starts with three floats.
     * When present, this buffer supplies vertices instead of the object array.
     */
    public ByteBuffer vertexData;
    /**
     * Vertex-record size in bytes, or zero for tightly packed positions.
     * Object-array input supports zero or 12; use vertexData for other strides.
     */
    public long stride;
    public int[] indices;
    public byte[] materialIndices;
    public float weldTolerance;
    public int vertexCount;
    public int triangleCount;
    public boolean weldVertices;
    public boolean useMedianSplit;
    public boolean identifyEdges;
    public boolean clockWiseWinding;
}
