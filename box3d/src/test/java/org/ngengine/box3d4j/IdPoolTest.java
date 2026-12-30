package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3AllocId;
import static org.ngengine.box3d4j.B3.b3CreateIdPool;
import static org.ngengine.box3d4j.B3.b3DestroyIdPool;
import static org.ngengine.box3d4j.B3.b3FreeId;
import static org.ngengine.box3d4j.B3.b3GetByteCount;
import static org.ngengine.box3d4j.B3.b3GetIdBytes;
import static org.ngengine.box3d4j.B3.b3GetIdCapacity;
import static org.ngengine.box3d4j.B3.b3GetIdCount;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

final class IdPoolTest {
    @Test
    void idsAreReusedInUpstreamLifoOrder() {
        b3IdPool pool = b3CreateIdPool();
        assertEquals(128, b3GetIdBytes(pool));
        for (int i = 0; i < 40; ++i) {
            assertEquals(i, b3AllocId(pool));
        }
        b3FreeId(pool, 5);
        b3FreeId(pool, 17);
        b3FreeId(pool, 39);
        assertEquals(37, b3GetIdCount(pool));
        assertEquals(40, b3GetIdCapacity(pool));
        assertEquals(39, b3AllocId(pool));
        assertEquals(17, b3AllocId(pool));
        assertEquals(5, b3AllocId(pool));
        b3DestroyIdPool(pool);
        assertEquals(0, b3GetByteCount());
    }

    @Test
    void freeStorageGrowsLikeUpstreamArray() {
        b3IdPool pool = b3CreateIdPool();
        for (int i = 0; i < 80; ++i) {
            b3AllocId(pool);
        }
        for (int i = 0; i < 40; ++i) {
            b3FreeId(pool, i);
        }
        assertEquals(64 * Integer.BYTES, b3GetIdBytes(pool));
        b3DestroyIdPool(pool);
        assertEquals(0, b3GetByteCount());
    }
}
