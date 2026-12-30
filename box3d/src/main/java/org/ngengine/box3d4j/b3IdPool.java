package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * LIFO integer-id pool. Mirrors Box3D's internal {@code b3IdPool}.
 */
public class b3IdPool {
    public int[] freeArray;
    public int freeCount;
    public int nextIndex;
    ByteBuffer allocation;
}
