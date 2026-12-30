package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * Release callback receiving the size rounded to the allocator alignment.
 * This is the current native free signature; {@link b3FreeFcn} remains available
 * for existing one-argument callbacks.
 */
@FunctionalInterface
public interface b3SizedFreeFcn extends b3FreeFcn {
    @Override
    void invoke(ByteBuffer memory, long size);

    @Override
    default void invoke(ByteBuffer memory) {
        invoke(memory, memory == null ? 0 : memory.capacity());
    }
}
