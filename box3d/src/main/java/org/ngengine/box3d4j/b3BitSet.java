package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * Packed bit set. Mirrors Box3D's internal {@code b3BitSet}.
 */
public class b3BitSet {
    public long[] bits;
    public int blockCapacity;
    public int blockCount;
    ByteBuffer allocation;
}
