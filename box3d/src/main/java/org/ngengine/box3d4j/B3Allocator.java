package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * Engine-supplied allocator hook matching Box3D's size/alignment callback.
 */
@FunctionalInterface
public interface B3Allocator extends b3AllocFcn {
    ByteBuffer allocate(int size, int alignment);

    @Override
    default ByteBuffer invoke(int size, int alignment) {
        return allocate(size, alignment);
    }
}
