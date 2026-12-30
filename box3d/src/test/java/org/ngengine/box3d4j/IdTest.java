package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_IS_NULL;
import static org.ngengine.box3d4j.B3.b3LoadBodyId;
import static org.ngengine.box3d4j.B3.b3LoadContactId;
import static org.ngengine.box3d4j.B3.b3LoadJointId;
import static org.ngengine.box3d4j.B3.b3LoadShapeId;
import static org.ngengine.box3d4j.B3.b3LoadWorldId;
import static org.ngengine.box3d4j.B3.b3StoreBodyId;
import static org.ngengine.box3d4j.B3.b3StoreContactId;
import static org.ngengine.box3d4j.B3.b3StoreJointId;
import static org.ngengine.box3d4j.B3.b3StoreShapeId;
import static org.ngengine.box3d4j.B3.b3StoreWorldId;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.B3.b3_nullContactId;
import static org.ngengine.box3d4j.B3.b3_nullJointId;
import static org.ngengine.box3d4j.B3.b3_nullShapeId;
import static org.ngengine.box3d4j.B3.b3_nullWorldId;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of upstream test_id.c plus world/contact coverage.
 */
final class IdTest {
    @Test
    void packedIdsRoundTrip() {
        long value = 0x0123456789ABCDEFL;
        assertEquals(value, b3StoreBodyId(b3LoadBodyId(value)));
        assertEquals(value, b3StoreShapeId(b3LoadShapeId(value)));
        assertEquals(value, b3StoreJointId(b3LoadJointId(value)));

        int worldValue = 0x89ABCDEF;
        assertEquals(worldValue, b3StoreWorldId(b3LoadWorldId(worldValue)));

        int[] contactValues = { 0x89ABCDEF, 0x0000FEDC, 0x76543210 };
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
