package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CLZ32;
import static org.ngengine.box3d4j.B3.b3ClearBit;
import static org.ngengine.box3d4j.B3.b3CountSetBits;
import static org.ngengine.box3d4j.B3.b3CreateBitSet;
import static org.ngengine.box3d4j.B3.b3DestroyBitSet;
import static org.ngengine.box3d4j.B3.b3GetBit;
import static org.ngengine.box3d4j.B3.b3GetBitSetBytes;
import static org.ngengine.box3d4j.B3.b3GetByteCount;
import static org.ngengine.box3d4j.B3.b3InPlaceUnion;
import static org.ngengine.box3d4j.B3.b3LowerPowerOf2Exponent;
import static org.ngengine.box3d4j.B3.b3SetBit;
import static org.ngengine.box3d4j.B3.b3SetBitCountAndClear;
import static org.ngengine.box3d4j.B3.b3SetBitGrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Translation of upstream test_bitset.c with growth/union coverage.
 */
final class BitSetTest {
    private static final int COUNT = 169;

    @Test
    void bitMathMatchesUpstream() {
        assertEquals(28, b3CLZ32(9));
        for (int i = 1; i < 1000; ++i) {
            assertEquals((int) Math.floor(Math.log(i) / Math.log(2.0)), b3LowerPowerOf2Exponent(i), "i=" + i);
        }
    }

    @Test
    void fibonacciBitsMatchUpstream() {
        b3BitSet bitSet = b3CreateBitSet(COUNT);
        b3SetBitCountAndClear(bitSet, COUNT);
        boolean[] values = new boolean[COUNT];
        int i1 = 0;
        int i2 = 1;
        b3SetBit(bitSet, i1);
        values[i1] = true;
        while (i2 < COUNT) {
            b3SetBit(bitSet, i2);
            values[i2] = true;
            int next = i1 + i2;
            i1 = i2;
            i2 = next;
        }
        for (int i = 0; i < COUNT; ++i) {
            assertEquals(values[i], b3GetBit(bitSet, i), "bit " + i);
        }
        assertEquals(12, b3CountSetBits(bitSet));
        assertEquals(24, b3GetBitSetBytes(bitSet));
        b3DestroyBitSet(bitSet);
        assertEquals(0, b3GetByteCount());
    }

    @Test
    void growthClearAndUnionPreserveCBehavior() {
        b3BitSet a = b3CreateBitSet(0);
        b3SetBitGrow(a, 130);
        assertEquals(3, a.blockCount);
        assertEquals(4, a.blockCapacity);
        assertTrue(b3GetBit(a, 130));
        b3ClearBit(a, 130);
        assertFalse(b3GetBit(a, 130));

        b3BitSet b = b3CreateBitSet(192);
        b3SetBitCountAndClear(b, 192);
        b3SetBit(b, 65);
        b3InPlaceUnion(a, b);
        assertTrue(b3GetBit(a, 65));
        b3DestroyBitSet(a);
        b3DestroyBitSet(b);
        assertEquals(0, b3GetByteCount());
    }
}
