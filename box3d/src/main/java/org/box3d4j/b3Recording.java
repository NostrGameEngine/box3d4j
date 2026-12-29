package org.box3d4j;

import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.HashMap;

/**
 * Opaque growable recording buffer. Create with {@link B3#b3CreateRecording(int)}.
 */
public final class b3Recording {
    byte[] data;
    ByteBuffer allocation;
    int size;
    boolean destroyed;
    boolean revised;
    boolean haveBounds;
    b3AABB accumulatedBounds;
    final ArrayList<Integer> registryKinds = new ArrayList<>();
    final ArrayList<Long> registryHashes = new ArrayList<>();
    final ArrayList<byte[]> registryBytes = new ArrayList<>();
    final ArrayList<ByteBuffer> registryAllocations = new ArrayList<>();
    final ArrayList<Integer> registryHashNext = new ArrayList<>();
    final HashMap<Long, Integer> registryDedupMap = new HashMap<>();
    final ArrayList<Long> tagKeys = new ArrayList<>();
    final ArrayList<Long> tagIds = new ArrayList<>();
    final ArrayList<byte[]> tagNames = new ArrayList<>();

    b3Recording(int byteCapacity) {
        int capacity = byteCapacity > 0 ? byteCapacity : 65536;
        data = new byte[capacity];
        allocation = B3.b3Alloc(capacity);
    }
}
