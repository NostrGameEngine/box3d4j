package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * Legacy release callback, retained as a one-argument functional interface.
 * Implement {@link b3SizedFreeFcn} to receive the aligned byte count as well.
 */
@FunctionalInterface
public interface b3FreeFcn {
    void invoke(ByteBuffer memory);

    /**
     * Releases a buffer with its aligned size. Legacy callbacks ignore the size.
     *
     * @param memory buffer to release
     * @param size allocation size rounded up to the allocator alignment, in bytes
     */
    default void invoke(ByteBuffer memory, long size) {
        invoke(memory);
    }
}
