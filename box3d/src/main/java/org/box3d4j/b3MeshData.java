package org.box3d4j;

/**
 * Sorted triangle collision BVH with explicit Java arrays replacing native tail offsets.
 */
public class b3MeshData {
    public long version;
    public int byteCount;
    public long hash;
    public b3AABB bounds = new b3AABB();
    public float surfaceArea;
    public int treeHeight;
    public int degenerateCount;
    public int nodeOffset;
    public int nodeCount;
    public int vertexOffset;
    public int vertexCount;
    public int triangleOffset;
    public int triangleCount;
    public int materialOffset;
    public int materialCount;
    public int flagsOffset;
    public int padding;
    public int edgeAngleOffset;
    public int vertexFlagOffset;
    public int vertexRingOffset;

    public b3MeshNode[] nodes = new b3MeshNode[0];
    public b3Vec3[] vertices = new b3Vec3[0];
    public b3MeshTriangle[] triangles = new b3MeshTriangle[0];
    public byte[] materialIndices = new byte[0];
    public byte[] flags = new byte[0];

    // Derived adjacency data is separate from the version 11 snapshot geometry.
    byte[] edgeAngles;
    byte[] vertexFlags;
    int[] ringStarts;
    short[] ringEntries;

    /**
     * Encodes a self-contained Box3D 804557e geometry blob with a content hash.
     */
    public byte[] toCurrentBytes() {
        return B3MeshFormat.write(this, false, true);
    }

    /**
     * Reads and validates geometry from either supported native revision.
     */
    public static b3MeshData fromBytes(byte[] bytes) {
        return B3MeshFormat.read(bytes);
    }
}
