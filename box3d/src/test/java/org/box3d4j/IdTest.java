package org.box3d4j;

import org.junit.jupiter.api.Test;

import static org.box3d4j.B3.*;
import static org.junit.jupiter.api.Assertions.*;

/** Direct translation of upstream test_id.c plus world/contact coverage. */
final class IdTest {
    @Test
    void packedIdsRoundTrip() {
        long value = 0x0123456789ABCDEFL;
        assertEquals(value, b3StoreBodyId(b3LoadBodyId(value)));
        assertEquals(value, b3StoreShapeId(b3LoadShapeId(value)));
        assertEquals(value, b3StoreJointId(b3LoadJointId(value)));

        int worldValue = 0x89ABCDEF;
        assertEquals(worldValue, b3StoreWorldId(b3LoadWorldId(worldValue)));

        int[] contactValues = {0x89ABCDEF, 0x0000FEDC, 0x76543210};
        int[] roundTrip = new int[3];
        b3StoreContactId(b3LoadContactId(contactValues), roundTrip);
        assertArrayEquals(contactValues, roundTrip);
    }

    @Test
    void zeroInitializedIdsAreNull() {
        assertTrue(B3_IS_NULL(b3_nullWorldId));
        assertTrue(B3_IS_NULL(b3_nullBodyId));
        assertTrue(B3_IS_NULL(b3_nullShapeId));
        assertTrue(B3_IS_NULL(b3_nullJointId));
        assertTrue(B3_IS_NULL(b3_nullContactId));
        assertFalse(B3_IS_NULL(new b3BodyId(1, 0, 1)));
    }
}
