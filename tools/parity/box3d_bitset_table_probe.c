// SPDX-License-Identifier: MIT

#include "bitset.h"
#include "ctz.h"
#include "id_pool.h"
#include "table.h"

#include <stdio.h>
#include <inttypes.h>

#define COUNT 169
#define SET_SPAN 317
#define ITEM_COUNT ((SET_SPAN * SET_SPAN - SET_SPAN) / 2)

int main(void)
{
    b3BitSet bitSet = b3CreateBitSet(COUNT);
    b3SetBitCountAndClear(&bitSet, COUNT);
    int i1 = 0, i2 = 1;
    b3SetBit(&bitSet, i1);
    while (i2 < COUNT)
    {
        b3SetBit(&bitSet, i2);
        int next = i1 + i2;
        i1 = i2;
        i2 = next;
    }
    printf("bitset %u %u %d %d\n", bitSet.blockCapacity, bitSet.blockCount,
           b3GetBitSetBytes(&bitSet), b3CountSetBits(&bitSet));
    b3DestroyBitSet(&bitSet);

    b3HashSet set = b3CreateSet(16);
    for (int i = 0; i < SET_SPAN; ++i)
    {
        for (int j = i + 1; j < SET_SPAN; ++j)
        {
            b3AddKey(&set, b3ShapePairKey(i, j, 0));
        }
    }
    int filled = set.count;
    int capacity = set.capacity;
    int bytes = b3GetHashSetBytes(&set);
    int removed = 0;
    for (int i = 0; i < SET_SPAN; ++i)
    {
        if (b3RemoveKey(&set, b3ShapePairKey(i, i + 1, 0)))
        {
            removed += 1;
        }
    }
    printf("table %d %d %d %d %d %d %d\n", b3BoundingPowerOf2(3008), b3RoundUpPowerOf2(3008),
           filled, capacity, bytes, removed, set.count);
    b3DestroySet(&set);

    b3IdPool pool = b3CreateIdPool();
    for (int i = 0; i < 40; ++i)
    {
        b3AllocId(&pool);
    }
    b3FreeId(&pool, 5);
    b3FreeId(&pool, 17);
    b3FreeId(&pool, 39);
    int reused1 = b3AllocId(&pool);
    int reused2 = b3AllocId(&pool);
    int reused3 = b3AllocId(&pool);
    printf("idpool %d %d %d %d %d %d\n", b3GetIdCount(&pool), b3GetIdCapacity(&pool), b3GetIdBytes(&pool),
           reused1, reused2, reused3);
    b3DestroyIdPool(&pool);
    printf("bytes %" PRId64 "\n", b3GetByteCount());
    return 0;
}
