package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Alloc;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Free;
import static org.ngengine.box3d4j.B3.b3GetByteCount;
import static org.ngengine.box3d4j.B3.b3ResetAllocator;
import static org.ngengine.box3d4j.B3.b3SetAllocator;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

final class AllocatorTest {
    @AfterEach
    void restoreAllocator() {
        b3ResetAllocator();
        assertEquals(0, b3GetByteCount());
    }

    @Test
    void allocationMatchesUpstreamSizeAndAlignmentContract() {
        AtomicInteger requestedSize = new AtomicInteger();
        AtomicInteger requestedAlignment = new AtomicInteger();
        b3SetAllocator((int size, int alignment) -> {
            requestedSize.set(size);
            requestedAlignment.set(alignment);
            return ByteBuffer.allocateDirect(size);
        });

        assertNull(b3Alloc(0));
        ByteBuffer memory = b3Alloc(65);
        assertEquals(96, requestedSize.get());
        assertEquals(32, requestedAlignment.get());
        assertEquals(65, b3GetByteCount());
        b3Free(memory, 65);
    }

    @Test
    void intFunctionAdapterReceivesRoundedSize() {
        AtomicInteger requestedSize = new AtomicInteger();
        b3SetAllocator((java.util.function.IntFunction<ByteBuffer>) (int size) -> {
            requestedSize.set(size);
            return ByteBuffer.allocateDirect(size);
        });
        ByteBuffer memory = b3Alloc(1);
        assertEquals(32, requestedSize.get());
        b3Free(memory, 1);
    }

    @Test
    void nativeNamedAllocatorAndFreeCallbacksAreBothInvoked() {
        java.util.concurrent.atomic.AtomicReference<ByteBuffer> released =
                new java.util.concurrent.atomic.AtomicReference<>();
        b3AllocFcn allocFcn = (int size, int alignment) -> ByteBuffer.allocateDirect(size);
        b3FreeFcn free = released::set;
        b3SetAllocator(allocFcn, free);
        ByteBuffer memory = b3Alloc(17);
        b3Free(memory, 17);
        assertSame(memory, released.get());
        assertEquals(0, b3GetByteCount());
    }

    @Test
    void cumulativeCountMatchesNativeBeyondTwoGiBAndRollsBackFailedHooks() throws Exception {
        ByteBuffer expected;
        try (InputStream input = getClass().getResourceAsStream("allocator-count.bin")) {
            assertNotNull(input);
            expected = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(long.class, B3.class.getMethod("b3GetByteCount").getReturnType());
        assertEquals(long.class, b3Counters.class.getField("byteCount").getType());
        long initial = b3GetByteCount();
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        long baseline = b3GetByteCount();
        List<Long> observed = new ArrayList<>();
        observed.add(0L);
        AtomicInteger depth = new AtomicInteger();
        AllocationProbeComplete stop = new AllocationProbeComplete();
        try {
            b3SetAllocator((int size, int alignment) -> {
                observed.add(b3GetByteCount() - baseline);
                assertEquals(b3GetByteCount(), b3World_GetCounters(world).byteCount);
                if (depth.getAndIncrement() == 0) {
                    try {
                        b3Alloc(1 << 30);
                        throw new AssertionError("nested allocation should fail in the custom hook");
                    } catch (AllocationProbeComplete failure) {
                        assertSame(stop, failure);
                        observed.add(b3GetByteCount() - baseline);
                        throw failure;
                    }
                }
                // No buffer is allocated. Both requests unwind through the normal failure path.
                throw stop;
            });
            assertSame(stop, assertThrows(AllocationProbeComplete.class, () -> b3Alloc(1 << 30)));
            observed.add(b3GetByteCount() - baseline);
            assertEquals(5, observed.size());
            for (long actual : observed) {
                assertEquals(expected.getLong(), actual);
            }
            assertFalse(expected.hasRemaining());
            assertEquals(baseline, b3GetByteCount());
        } finally {
            b3ResetAllocator();
            b3DestroyWorld(world);
        }
        assertEquals(initial, b3GetByteCount());
    }

    @Test
    void roundedCapacityCannotOverflowTheJavaBufferLimit() {
        AtomicInteger calls = new AtomicInteger();
        b3SetAllocator((int size, int alignment) -> {
            calls.incrementAndGet();
            return ByteBuffer.allocate(1);
        });
        for (int excess = 0; excess < 31; excess++) {
            int size = Integer.MAX_VALUE - excess;
            assertThrows(IllegalArgumentException.class, () -> b3Alloc(size));
        }
        assertEquals(0, calls.get());
        assertEquals(0, b3GetByteCount());
        AllocationProbeComplete stop = new AllocationProbeComplete();
        b3SetAllocator((int size, int alignment) -> {
            assertEquals(Integer.MAX_VALUE - 31, size);
            throw stop;
        });
        assertSame(stop, assertThrows(AllocationProbeComplete.class, () -> b3Alloc(Integer.MAX_VALUE - 31)));
        assertEquals(0, b3GetByteCount());
    }

    @Test
    void sizedReleaseAndAlignedRequestsMatchCurrentNativeReference() throws Exception {
        ByteBuffer expected;
        try (InputStream input = getClass().getResourceAsStream("allocator-alignment.bin")) {
            assertNotNull(input);
            expected = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        int[] calls = new int[4];
        long[] freeSize = { 0 };
        b3SetAllocator((int size, int alignment) -> {
            calls[0]++;
            calls[1] = size;
            calls[2] = alignment;
            return ByteBuffer.allocateDirect(size + alignment - 1).alignedSlice(alignment);
        }, (java.nio.ByteBuffer memory, long size) -> {
            calls[3]++;
            freeSize[0] = size;
        });
        int count = expected.getInt();
        for (int i = 0; i < count; i++) {
            int request = expected.getInt();
            ByteBuffer memory = b3Alloc(request);
            boolean released = false;
            try {
                assertEquals(expected.getInt(), calls[0], "allocation count");
                assertEquals(expected.getInt(), calls[1], "rounded allocation size");
                assertEquals(expected.getInt(), calls[2], "allocation alignment");
                assertEquals(expected.getInt(), memory == null ? 0 : memory.alignmentOffset(0, 32));
                assertEquals(expected.getLong(), b3GetByteCount(), "requested bytes before release");
                b3Free(memory, request);
                released = true;
                assertEquals(expected.getInt(), calls[3], "release count");
                assertEquals(expected.getLong(), freeSize[0], "rounded release size");
                assertEquals(expected.getLong(), b3GetByteCount(), "requested bytes after release");
            } finally {
                if (!released) {
                    b3Free(memory, request);
                }
            }
        }
        assertFalse(expected.hasRemaining());
    }

    @Test
    void defaultDirectBuffersAreAlignedAcrossLiveAllocationSizes() {
        // Exercise many simultaneous buffers so an allocator's incidental first address is insufficient.
        b3SetAllocator(null, null);
        ByteBuffer[] buffers = new ByteBuffer[257];
        try {
            for (int size = 1; size <= buffers.length; size++) {
                ByteBuffer memory = buffers[size - 1] = b3Alloc(size);
                assertTrue(memory.isDirect());
                assertEquals((size + 31) & ~31, memory.capacity());
                assertEquals(0, memory.alignmentOffset(0, 32), "request=" + size);
            }
            assertEquals(257L * 258 / 2, b3GetByteCount());
        } finally {
            for (int i = 0; i < buffers.length; i++) {
                b3Free(buffers[i], i + 1);
            }
        }
    }

    private static final class AllocationProbeComplete extends Error {
    }

}
