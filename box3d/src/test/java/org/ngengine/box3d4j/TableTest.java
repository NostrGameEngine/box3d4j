package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3AddKey;
import static org.ngengine.box3d4j.B3.b3BoundingPowerOf2;
import static org.ngengine.box3d4j.B3.b3ClearSet;
import static org.ngengine.box3d4j.B3.b3ContainsKey;
import static org.ngengine.box3d4j.B3.b3CreateSet;
import static org.ngengine.box3d4j.B3.b3DestroySet;
import static org.ngengine.box3d4j.B3.b3GetByteCount;
import static org.ngengine.box3d4j.B3.b3RemoveKey;
import static org.ngengine.box3d4j.B3.b3RoundUpPowerOf2;
import static org.ngengine.box3d4j.B3.b3ShapePairKey;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of upstream test_table.c.
 */
final class TableTest {
    private static final int SET_SPAN = 317;
    private static final int ITEM_COUNT = (SET_SPAN * SET_SPAN - SET_SPAN) / 2;

    @Test
    void openAddressedTableMatchesUpstreamScenario() {
        int power = b3BoundingPowerOf2(3008);
        assertEquals(12, power);
        assertEquals(1 << power, b3RoundUpPowerOf2(3008));

        boolean[] removed = new boolean[ITEM_COUNT];
        b3HashSet set = b3CreateSet(16);
        for (int i = 0; i < SET_SPAN; ++i) {
            for (int j = i + 1; j < SET_SPAN; ++j) {
                assertFalse(b3AddKey(set, b3ShapePairKey(i, j, 0)));
            }
        }
        assertEquals(ITEM_COUNT, set.count);
        assertEquals(131072, set.capacity);

        int k = 0;
        int removeCount = 0;
        for (int i = 0; i < SET_SPAN; ++i) {
            for (int j = i + 1; j < SET_SPAN; ++j) {
                if (j == i + 1) {
                    assertTrue(b3RemoveKey(set, b3ShapePairKey(i, j, 0)));
                    removed[k++] = true;
                    removeCount += 1;
                } else {
                    removed[k++] = false;
                }
            }
        }
        assertEquals(ITEM_COUNT - removeCount, set.count);

        k = 0;
        for (int i = 0; i < SET_SPAN; ++i) {
            for (int j = i + 1; j < SET_SPAN; ++j) {
                assertTrue(b3ContainsKey(set, b3ShapePairKey(j, i, 0)) || removed[k], "pair " + i + "," + j);
                k += 1;
            }
        }
        for (int i = 0; i < SET_SPAN; ++i) {
            for (int j = i + 1; j < SET_SPAN; ++j) {
                b3RemoveKey(set, b3ShapePairKey(i, j, 0));
            }
        }
        assertEquals(0, set.count);
        b3DestroySet(set);
        assertEquals(0, b3GetByteCount());
    }

    @Test
    void duplicateClearAndChildKeySemanticsAreStable() {
        b3HashSet set = b3CreateSet(17);
        assertEquals(32, set.capacity);
        long key = b3ShapePairKey(9, 3, 77);
        assertEquals(key, b3ShapePairKey(3, 9, 77));
        assertFalse(b3AddKey(set, key));
        assertTrue(b3AddKey(set, key));
        assertEquals(1, set.count);
        b3ClearSet(set);
        assertEquals(0, set.count);
        assertFalse(b3ContainsKey(set, key));
        b3DestroySet(set);
        assertEquals(0, b3GetByteCount());
    }
}
