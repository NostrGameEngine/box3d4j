package org.ngengine.box3d4j;

import java.nio.ByteBuffer;

/**
 * User allocation callback matching Box3D's {@code b3AllocFcn}.
 */
@FunctionalInterface
public interface b3AllocFcn {
    ByteBuffer invoke(int size, int alignment);
}
