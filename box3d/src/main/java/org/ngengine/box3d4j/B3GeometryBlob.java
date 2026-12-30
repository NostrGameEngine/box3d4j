package org.ngengine.box3d4j;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/**
 * Bounds and content-hash checks shared by current geometry readers.
 */
final class B3GeometryBlob {
    private B3GeometryBlob() {
    }

    static ByteBuffer open(byte[] source, long version, int headerBytes, int sizeOffset) {
        if (source == null || source.length < headerBytes) {
            throw new IllegalArgumentException("truncated geometry header");
        }
        ByteBuffer bytes = ByteBuffer.wrap(source.clone()).order(ByteOrder.LITTLE_ENDIAN);
        if (bytes.getLong(0) != version) {
            throw new IllegalArgumentException("unsupported geometry format version");
        }
        if (bytes.getInt(sizeOffset) != source.length) {
            throw new IllegalArgumentException("geometry byte count does not match its blob");
        }
        long hash = bytes.getLong(8);
        bytes.putLong(8, 0);
        long computed = B3.b3Hash64NonZero(bytes.array(), source.length);
        bytes.putLong(8, hash);
        if (hash != computed) {
            throw new IllegalArgumentException("geometry content hash mismatch");
        }
        return bytes;
    }

    static void range(ByteBuffer bytes, int offset, int width, long count, int headerBytes) {
        if (offset < headerBytes || offset > bytes.limit() || (offset & 7) != 0 || count < 0 || width < 1
                || count > (bytes.limit() - (long) offset) / width) {
            throw new IllegalArgumentException("geometry array lies outside its blob");
        }
    }

    static b3Vec3 vec(ByteBuffer bytes, int offset) {
        return new b3Vec3(bytes.getFloat(offset), bytes.getFloat(offset + 4), bytes.getFloat(offset + 8));
    }

    static b3AABB bounds(ByteBuffer bytes, int offset) {
        b3AABB bounds = new b3AABB(vec(bytes, offset), vec(bytes, offset + 12));
        if (!B3.b3IsValidAABB(bounds)) {
            throw new IllegalArgumentException("invalid geometry bounds");
        }
        return bounds;
    }
}
