package org.box3d4j;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * The self-contained height-field layouts from Box3D f36d061 and 804557e.
 */
final class B3HeightFieldFormat {
    static final long VERSION = 0x8e41e5fb084848f8L;
    static final long CURRENT = 0x5a69a297d7ace1cdL;
    static final int HEADER_BYTES = 96;

    private B3HeightFieldFormat() {
    }

    static b3HeightFieldData read(byte[] source) {
        boolean current = source != null && source.length >= 8
                && ByteBuffer.wrap(source).order(ByteOrder.LITTLE_ENDIAN).getLong(0) == CURRENT;
        int header = HEADER_BYTES;
        ByteBuffer bytes = B3GeometryBlob.open(source, current ? CURRENT : VERSION, header, 16);
        b3HeightFieldData field = new b3HeightFieldData();
        field.version = current ? CURRENT : VERSION;
        field.hash = bytes.getLong(8);
        field.byteCount = bytes.getInt(16);
        field.aabb = B3GeometryBlob.bounds(bytes, 20);
        field.minHeight = bytes.getFloat(44);
        field.maxHeight = bytes.getFloat(48);
        field.heightScale = bytes.getFloat(52);
        field.scale = B3GeometryBlob.vec(bytes, 56);
        field.columnCount = bytes.getInt(68);
        field.rowCount = bytes.getInt(72);
        field.heightsOffset = bytes.getInt(76);
        field.materialOffset = bytes.getInt(80);
        field.flagsOffset = bytes.getInt(84);
        int clockwise = Byte.toUnsignedInt(bytes.get(current ? 92 : 88));
        if (field.columnCount < 2 || field.rowCount < 2 || clockwise > 1) {
            throw new IllegalArgumentException("invalid height-field grid");
        }
        field.clockwise = clockwise != 0;
        field.padding = new byte[current ? 3 : 7];
        for (int i = 0; i < field.padding.length; i++) {
            field.padding[i] = bytes.get((current ? 93 : 89) + i);
        }
        long heightCount = (long) field.columnCount * field.rowCount;
        long cellCount = (long) (field.columnCount - 1) * (field.rowCount - 1);
        B3GeometryBlob.range(bytes, field.heightsOffset, 2, heightCount, header);
        B3GeometryBlob.range(bytes, field.materialOffset, 1, cellCount, header);
        B3GeometryBlob.range(bytes, field.flagsOffset, 1, 2 * cellCount, header);
        field.compressedHeights = new char[(int) heightCount];
        field.materialIndices = new byte[(int) cellCount];
        field.flags = new byte[(int) (2 * cellCount)];
        for (int i = 0; i < heightCount; i++) {
            field.compressedHeights[i] = bytes.getChar(field.heightsOffset + 2 * i);
        }
        for (int i = 0; i < cellCount; i++) {
            field.materialIndices[i] = bytes.get(field.materialOffset + i);
        }
        for (int i = 0; i < 2 * cellCount; i++) {
            field.flags[i] = bytes.get(field.flagsOffset + i);
        }
        if (current) {
            field.vertexFlagOffset = bytes.getInt(88);
            int length = (int) ((heightCount + 7) / 8);
            B3GeometryBlob.range(bytes, field.vertexFlagOffset, 1, length, header);
            field.vertexFlags = new byte[length];
            bytes.position(field.vertexFlagOffset).get(field.vertexFlags);
        }
        return field;
    }

    static byte[] write(b3HeightFieldData field, boolean clearHash) {
        return write(field, clearHash, field != null && field.version == CURRENT);
    }

    static byte[] write(b3HeightFieldData field, boolean clearHash, boolean current) {
        if (field == null || field.rowCount < 2 || field.columnCount < 2) {
            throw new IllegalArgumentException("height fields require at least two rows and columns");
        }
        long heightCount = (long) field.rowCount * field.columnCount;
        long cellCount = (long) (field.rowCount - 1) * (field.columnCount - 1);
        if (field.compressedHeights.length < heightCount || field.materialIndices.length < cellCount
                || field.flags.length < 2 * cellCount) {
            throw new IllegalArgumentException("height-field arrays are shorter than the declared grid");
        }
        long heightsOffset = HEADER_BYTES;
        long materialOffset = heightsOffset + align8(2 * heightCount);
        long flagsOffset = materialOffset + align8(cellCount);
        long byteCount = flagsOffset + align8(2 * cellCount);
        long vertices = byteCount;
        if (current) {
            byteCount += align8((heightCount + 7) / 8);
        }
        if (byteCount > Integer.MAX_VALUE) {
            throw new IllegalArgumentException("height-field blob exceeds the native 32-bit size limit");
        }
        ByteBuffer bytes = ByteBuffer.allocate((int) byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, current ? CURRENT : VERSION);
        bytes.putInt(16, (int) byteCount);
        putVec3(bytes, 20, field.aabb.lowerBound);
        putVec3(bytes, 32, field.aabb.upperBound);
        bytes.putFloat(44, field.minHeight);
        bytes.putFloat(48, field.maxHeight);
        bytes.putFloat(52, field.heightScale);
        putVec3(bytes, 56, field.scale);
        bytes.putInt(68, field.columnCount);
        bytes.putInt(72, field.rowCount);
        bytes.putInt(76, (int) heightsOffset);
        bytes.putInt(80, (int) materialOffset);
        bytes.putInt(84, (int) flagsOffset);
        if (current) {
            bytes.putInt(88, (int) vertices);
            byte[] flags = field.vertexFlags == null ? B3MeshNeighbors.heightFlags(field) : field.vertexFlags;
            bytes.position((int) vertices).put(flags);
        }
        bytes.put(current ? 92 : 88, (byte) (field.clockwise ? 1 : 0));
        for (int i = 0; i < heightCount; i++) {
            bytes.putChar((int) heightsOffset + 2 * i, field.compressedHeights[i]);
        }
        for (int i = 0; i < cellCount; i++) {
            bytes.put((int) materialOffset + i, field.materialIndices[i]);
        }
        for (int i = 0; i < 2 * cellCount; i++) {
            bytes.put((int) flagsOffset + i, field.flags[i]);
        }
        if (!clearHash) {
            bytes.putLong(8, B3.b3Hash64NonZero(bytes.array(), (int) byteCount));
        }
        return bytes.array();
    }

    private static long align8(long value) {
        return (value + 7) & ~7L;
    }

    private static void putVec3(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }
}
