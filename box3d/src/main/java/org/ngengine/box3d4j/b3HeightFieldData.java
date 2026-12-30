package org.ngengine.box3d4j;

/**
 * Quantized height field with explicit Java arrays replacing native tail offsets.
 */
public class b3HeightFieldData {
    public long version;
    public int byteCount;
    public long hash;
    public b3AABB aabb = new b3AABB();
    public float minHeight;
    public float maxHeight;
    public float heightScale;
    public b3Vec3 scale = new b3Vec3();
    public int columnCount;
    public int rowCount;
    public int heightsOffset;
    public int materialOffset;
    public int flagsOffset;
    public int vertexFlagOffset;
    byte[] vertexFlags;
    public boolean clockwise;
    public byte[] padding = new byte[3];

    /**
     * Unsigned 16-bit samples, represented as Java chars.
     */
    public char[] compressedHeights = new char[0];
    public byte[] materialIndices = new byte[0];
    public byte[] flags = new byte[0];

    /**
     * Encodes a self-contained native geometry blob with a content hash.
     */
    public byte[] toBytes() {
        return B3HeightFieldFormat.write(this, false);
    }

    /**
     * Reads and validates geometry from the native layout.
     */
    public static b3HeightFieldData fromBytes(byte[] bytes) {
        return B3HeightFieldFormat.read(bytes);
    }
}
