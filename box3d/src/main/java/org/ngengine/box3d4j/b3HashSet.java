package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * Deterministic open-addressed hash set. Mirrors Box3D's {@code b3HashSet}.
 */
public class b3HashSet {
    public b3SetItem[] items;
    public int capacity;
    public int count;
    ByteBuffer allocation;
}
