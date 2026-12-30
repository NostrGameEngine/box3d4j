package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3DynamicTree_BoxCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Create;
import static org.ngengine.box3d4j.B3.b3DynamicTree_CreateProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_DestroyProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_EnlargeProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_MoveProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Query;
import static org.ngengine.box3d4j.B3.b3DynamicTree_QueryClosest;
import static org.ngengine.box3d4j.B3.b3DynamicTree_RayCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Rebuild;
import static org.ngengine.box3d4j.B3.b3DynamicTree_SetCategoryBits;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class PairedTreeMutationTest {
    @Test
    void proxyBoundsKeepValueSemanticsAcrossInPlaceStorageUpdates() {
        b3DynamicTree tree = b3DynamicTree_Create(1);
        b3AABB input = new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1));
        int id = B3PairedTree.createProxy(tree, input, 1, 123, false);
        input.upperBound.x = 100;
        assertEquals(1, tree.nodes[tree.proxies[id].node].aabb.upperBound.x);
        b3AABB moved = new b3AABB(new b3Vec3(2, 0, 0), new b3Vec3(3, 1, 1));
        B3PairedTree.moveProxy(tree, id, moved, false);
        moved.lowerBound.x = -100;
        assertEquals(2, tree.nodes[tree.proxies[id].node].aabb.lowerBound.x);
        b3AABB marked = new b3AABB(new b3Vec3(4, 0, 0), new b3Vec3(5, 1, 1));
        B3PairedTree.markMovedConcurrent(tree, id, marked);
        marked.upperBound.x = 200;
        B3PairedTree.refit(tree);
        B3PairedTree.rebuild(tree, false);
        assertEquals(5, tree.nodes[tree.proxies[id].node].aabb.upperBound.x);
        B3PairedTree.validate(tree);
    }

    @Test
    void largePoolsRemainConsistentAndQueriesMatchBruteForceAfterRecycling() {
        b3DynamicTree tree = b3DynamicTree_Create(1);
        Map<Integer, b3AABB> active = new HashMap<>();
        for (int i = 0; i < 4096; i++) {
            b3Vec3 center = new b3Vec3(2 * (i % 64), 2 * (i / 64), 0);
            b3AABB bounds = new b3AABB(b3Sub(center, new b3Vec3(.45f, .45f, .45f)),
                    b3Add(center, new b3Vec3(.45f, .45f, .45f)));
            active.put(B3PairedTree.createProxy(tree, bounds, 1L << (i % 8), 0xfedcba9800000000L | i, false),
                    bounds);
        }
        for (int id : new ArrayList<>(active.keySet())) {
            if ((id & 1) == 0) {
                B3PairedTree.destroyProxy(tree, id);
                active.remove(id);
            }
        }
        for (int i = 0; i < 2048; i++) {
            b3Vec3 center = new b3Vec3(i % 64, i / 64, .5f);
            b3AABB bounds = new b3AABB(b3Sub(center, b3Vec3_one), b3Add(center, b3Vec3_one));
            active.put(B3PairedTree.createProxy(tree, bounds, 1L << (i % 8), 0xfedcba9800001000L | i, false),
                    bounds);
        }
        B3PairedTree.rebuild(tree, true);
        B3PairedTree.validate(tree);
        assertEquals(4096, tree.proxyCount);
        b3AABB query = new b3AABB(new b3Vec3(20, 20, -1), new b3Vec3(50, 50, 1));
        Set<Integer> expected = new HashSet<>();
        Set<Integer> actual = new HashSet<>();
        long mask = 0b10101;
        active.forEach((Integer id, b3AABB bounds) -> {
            if ((tree.proxies[id].categoryBits & mask) != 0 && b3AABB_Overlaps(query, bounds)) {
                expected.add(id);
            }
        });
        B3PairedTree.query(tree, query, mask, false, (int id, long user, Object context) -> {
            assertEquals(tree.proxies[id].userData, user);
            assertTrue(actual.add(id));
            return true;
        }, null);
        assertEquals(expected, actual);
        b3DynamicTree restored = B3PairedTree.load(B3PairedTree.save(tree), .5f);
        B3PairedTree.validate(restored);
        assertEquals(tree.proxyCount, restored.proxyCount);
    }

    @Test
    void concurrentMovedMarkingRetainsEveryLeafAndRefitsBeforeRebuild() throws Exception {
        int count = 256;
        b3DynamicTree tree = b3DynamicTree_Create(1);
        for (int i = 0; i < count; i++) {
            B3PairedTree.createProxy(tree, new b3AABB(new b3Vec3(i, 0, 0), new b3Vec3(i + .5f, .5f, .5f)),
                    -1L, i, false);
        }
        B3PairedTree.rebuild(tree, true);
        ExecutorService workers = Executors.newFixedThreadPool(4);
        try {
            for (int frame = 0; frame < 6; frame++) {
                List<Future<?>> tasks = new ArrayList<>();
                for (int worker = 0; worker < 4; worker++) {
                    int first = worker * count / 4;
                    int last = (worker + 1) * count / 4;
                    tasks.add(workers.submit(() -> {
                        b3Vec3 shift = new b3Vec3(.125f, .25f, .5f);
                        for (int id = first; id < last; id++) {
                            b3AABB before = tree.nodes[tree.proxies[id].node].aabb;
                            B3PairedTree.markMovedConcurrent(tree, id, new b3AABB(
                                    b3Add(before.lowerBound, shift), b3Add(before.upperBound, shift)));
                        }
                    }));
                }
                for (Future<?> task : tasks) {
                    task.get();
                }
                int[] moved = new int[count];
                assertEquals(count, B3PairedTree.gatherMoved(tree, moved));
                assertEquals(count, Arrays.stream(moved).distinct().count());
                B3PairedTree.refit(tree);
                B3PairedTree.validate(tree);
                assertEquals((frame + 1) * .125f, tree.nodes[0].aabb.lowerBound.x);
                assertEquals(count, B3PairedTree.rebuild(tree, false));
                assertEquals(0, B3PairedTree.gatherMoved(tree, moved));
                B3PairedTree.validate(tree);
            }
        } finally {
            workers.shutdownNow();
        }
    }

    @Test
    void callbacksMayReenterQueriesAndExceptionsDoNotPoisonLaterTraversal() {
        b3DynamicTree tree = b3DynamicTree_Create(1);
        for (int i = 0; i < 8; i++) {
            B3PairedTree.createProxy(tree, new b3AABB(new b3Vec3(2 * i, -.5f, -.5f),
                    new b3Vec3(2 * i + .5f, .5f, .5f)), 1, i, false);
        }
        B3PairedTree.rebuild(tree, true);
        b3AABB bounds = new b3AABB(new b3Vec3(-100, -100, -100), new b3Vec3(100, 100, 100));
        List<Integer> baseline = new ArrayList<>();
        List<Integer> actual = new ArrayList<>();
        B3PairedTree.query(tree, bounds, -1L, false, (int id, long user, Object context) -> baseline.add(id),
                null);
        boolean[] nested = { false };
        B3PairedTree.query(tree, bounds, -1L, false, (int id, long user, Object context) -> {
            actual.add(id);
            if (!nested[0]) {
                nested[0] = true;
                assertEquals(8, B3PairedTree.query(tree, bounds, -1L, false,
                        (int other, long data, Object ignored) -> {
                            B3PairedTree.rayCast(tree,
                                    new b3RayCastInput(new b3Vec3(-2, 0, 0), new b3Vec3(20, 0, 0), 1),
                                    -1L, false, (b3RayCastInput ray, int hit, long value, Object extra) -> {
                                        B3PairedTree.boxCast(tree,
                                                new b3BoxCastInput(new b3AABB(new b3Vec3(-2.5f, -.25f, -.25f),
                                                        new b3Vec3(-1.5f, .25f, .25f)), new b3Vec3(20, 0, 0),
                                                        1),
                                                -1L, false,
                                                (b3BoxCastInput box, int boxId, long boxData,
                                                        Object unused) -> {
                                                    B3PairedTree.queryClosest(tree, b3Vec3_zero, -1L, false,
                                                            (float minimum, int closestId, long closestData,
                                                                    Object empty) -> minimum,
                                                            null,
                                                            new float[] { Float.MAX_VALUE });
                                                    return box.maxFraction;
                                                }, null);
                                        return ray.maxFraction;
                                    }, null);
                            return true;
                        }, null).leafVisits);
            }
            return true;
        }, null);
        assertEquals(baseline, actual);
        assertThrows(IllegalStateException.class, () -> B3PairedTree.query(tree, bounds, -1L, false,
                (int id, long user, Object context) -> {
                    throw new IllegalStateException("callback failure");
                }, null));
        assertThrows(IllegalStateException.class,
                () -> B3PairedTree.queryClosest(tree, b3Vec3_zero, -1L, false,
                        (float minimum, int id, long user, Object context) -> {
                            throw new IllegalStateException("callback failure");
                        },
                        null, new float[] { Float.MAX_VALUE }));
        assertThrows(IllegalStateException.class,
                () -> B3PairedTree.rayCast(tree, new b3RayCastInput(new b3Vec3(-2, 0, 0),
                        new b3Vec3(20, 0, 0), 1), -1L, false,
                        (b3RayCastInput ray, int id, long user, Object context) -> {
                            throw new IllegalStateException("callback failure");
                        }, null));
        assertThrows(IllegalStateException.class,
                () -> B3PairedTree.boxCast(tree, new b3BoxCastInput(new b3AABB(
                        new b3Vec3(-2.5f, -.25f, -.25f), new b3Vec3(-1.5f, .25f, .25f)), new b3Vec3(20, 0, 0),
                        1),
                        -1L, false, (b3BoxCastInput box, int id, long user, Object context) -> {
                            throw new IllegalStateException("callback failure");
                        }, null));
        assertEquals(8,
                B3PairedTree.query(tree, bounds, -1L, false, (int id, long user, Object context) -> true,
                        null).leafVisits);
    }

    @Test
    void truncatedFilesAndCyclicFreeListsAreRejected() {
        b3DynamicTree tree = b3DynamicTree_Create(1);
        B3PairedTree.createProxy(tree, new b3AABB(b3Vec3_zero, b3Vec3_one), -1L, 0, false);
        byte[] valid = B3PairedTree.save(tree);
        assertThrows(IllegalArgumentException.class,
                () -> B3PairedTree.load(Arrays.copyOf(valid, valid.length - 1), 1));
        byte[] cycle = valid.clone();
        ByteBuffer.wrap(cycle).order(ByteOrder.LITTLE_ENDIAN).putInt(cycle.length - 4, 15);
        assertThrows(IllegalArgumentException.class, () -> B3PairedTree.load(cycle, 1));
        byte[] parent = valid.clone();
        ByteBuffer.wrap(parent).order(ByteOrder.LITTLE_ENDIAN).putInt(112 + 64, 0);
        assertThrows(IllegalArgumentException.class, () -> B3PairedTree.load(parent, 1));
        assertThrows(IllegalArgumentException.class, () -> B3PairedTree.load(valid, Float.NaN));
    }

    static b3Vec3 vec(ByteBuffer b) {
        return new b3Vec3(b.getFloat(), b.getFloat(), b.getFloat());
    }

    static void integer(ByteBuffer b, int actual, int step, String label) {
        int expected = b.getInt();
        if (expected != actual) {
            throw new AssertionError(
                    "step=" + step + " " + label + " expected=" + expected + " actual=" + actual);
        }
    }

    static float value(int id, float fraction, int mode) {
        return mode == 0 ? fraction
                : id % 4 == 0 ? -1.0F : id % 4 == 1 ? 0.5F * fraction : id % 4 == 2 ? 0.0F : fraction;
    }

    static void queries(ByteBuffer b, b3DynamicTree t, int step) {
        for (int q = 0; q < 4; q++) {
            int kind = b.getInt();
            long mask = b.getLong();
            boolean all = b.getInt() != 0;
            int mode = b.getInt();
            b3Vec3 point = vec(b);
            b3AABB bounds = new b3AABB(vec(b), vec(b));
            b3Vec3 delta = vec(b);
            float fraction = b.getFloat();
            float[] min = { b.getFloat() };
            java.util.ArrayList<long[]> events = new java.util.ArrayList<>();
            b3TreeStats stats;
            if (kind == 0) {
                stats = b3DynamicTree_Query(t, bounds, mask, all, (int id, long user, Object ctx) -> {
                    boolean go = mode == 0 || id % 4 != 0;
                    events.add(new long[] { id, user, 0, Float.floatToRawIntBits(go ? 1.0F : 0.0F) });
                    return go;
                }, null);
            } else if (kind == 1) {
                stats = b3DynamicTree_QueryClosest(t, point, mask, all,
                        (float minimum, int id, long user, Object ctx) -> {
                            float dd = org.ngengine.box3d4j.B3.b3DistanceSquared(point,
                                    org.ngengine.box3d4j.B3.b3AABB_Center(t.nodes[t.proxies[id].node].aabb));
                            events.add(new long[] { id, user, Float.floatToRawIntBits(minimum),
                                    Float.floatToRawIntBits(dd) });
                            return dd;
                        }, null, min);
            } else if (kind == 2) {
                stats = b3DynamicTree_RayCast(t, new b3RayCastInput(point, delta, fraction), mask, all,
                        (b3RayCastInput input, int id, long user, Object ctx) -> {
                            float v = value(id, input.maxFraction, mode);
                            events.add(new long[] { id, user, Float.floatToRawIntBits(input.maxFraction),
                                    Float.floatToRawIntBits(v) });
                            return v;
                        }, null);
            } else {
                stats = b3DynamicTree_BoxCast(t, new b3BoxCastInput(bounds, delta, fraction), mask, all,
                        (b3BoxCastInput input, int id, long user, Object ctx) -> {
                            float v = value(id, input.maxFraction, mode);
                            events.add(new long[] { id, user, Float.floatToRawIntBits(input.maxFraction),
                                    Float.floatToRawIntBits(v) });
                            return v;
                        }, null);
            }
            integer(b, Float.floatToRawIntBits(min[0]), step, "q=" + kind + " min");
            integer(b, stats.nodeVisits, step, "q=" + kind + " node visits");
            integer(b, stats.leafVisits, step, "q=" + kind + " leaf visits");
            integer(b, events.size(), step, "q=" + kind + " event count");
            for (int i = 0; i < events.size(); i++) {
                long[] e = events.get(i);
                integer(b, (int) e[0], step, "q=" + kind + " id[" + i + "]");
                if (b.getLong() != e[1]) {
                    throw new AssertionError("userdata");
                }
                integer(b, (int) e[2], step, "q=" + kind + " argument[" + i + "]");
                integer(b, (int) e[3], step, "q=" + kind + " result[" + i + "]");
            }
        }
    }

    @Test
    void nativeMutationsQueriesAndSaveLoadMatchUpstream() throws Exception {
        ByteBuffer b;
        try (final InputStream input = getClass()
                .getResourceAsStream("paired-tree-mutation.bin.gz")) {
            assertNotNull(input);
            try (final GZIPInputStream gzip = new GZIPInputStream(input)) {
                b = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        int count = b.getInt();
        assertEquals(1024, count);
        b3DynamicTree t = b3DynamicTree_Create(1);
        for (int step = 0; step < count; step++) {
            int op = b.getInt();
            int id = b.getInt();
            long category = b.getLong();
            long user = b.getLong();
            b3AABB bounds = new b3AABB(vec(b), vec(b));
            int result = 0;
            switch (op) {
                case 0:
                    result = b3DynamicTree_CreateProxy(t, bounds, category, user);
                    break;

                case 1:
                    b3DynamicTree_DestroyProxy(t, id);
                    break;

                case 2:
                    b3DynamicTree_MoveProxy(t, id, bounds);
                    break;

                case 3:
                    b3DynamicTree_EnlargeProxy(t, id, bounds);
                    break;

                case 4:
                    B3PairedTree.markMoved(t, id);
                    break;

                case 5:
                    B3PairedTree.markMovedConcurrent(t, id, bounds);
                    break;

                case 6:
                    B3PairedTree.clearMoved(t);
                    break;

                case 7:
                    result = b3DynamicTree_Rebuild(t, false);
                    break;

                case 8:
                    result = b3DynamicTree_Rebuild(t, true);
                    break;

                case 9:
                    B3PairedTree.refit(t);
                    break;

                case 10:
                    b3DynamicTree_SetCategoryBits(t, id, category);
                    break;

                default:
                    throw new AssertionError();

            }
            integer(b, result, step, "op=" + op + " result");
            integer(b, t.nodeEnd, step, "node end");
            integer(b, t.nodes.length, step, "node capacity");
            integer(b, t.proxyCount, step, "proxy count");
            integer(b, t.proxies.length, step, "proxy capacity");
            integer(b, t.pairFreeList, step, "pair free list");
            integer(b, t.proxyFreeList, step, "proxy free list");
            integer(b, t.dfsOrdered ? 1 : 0, step, "ordered");
            integer(b, (t.swapNodes != null) ? 1 : 0, step, "spare");
            integer(b, t.rebuildCapacity, step, "rebuild capacity");
            byte[] expected = new byte[t.nodeEnd * 32];
            b.get(expected);
            assertEquals(B3PairedTree.VERSION, t.version);
            assertEquals(t.nodes.length, t.nodeCapacity);
            assertEquals(t.proxies.length, t.proxyCapacity);
            byte[] actual = B3PairedTree.write(Arrays.copyOf(t.nodes, t.nodeEnd));
            int diff = Arrays.mismatch(expected, actual);
            if (diff != -1) {
                throw new AssertionError("step=" + step + " op=" + op + " node=" + (diff / 32) + " byte="
                        + diff + " expected=" + Byte.toUnsignedInt(expected[diff]) + " actual="
                        + Byte.toUnsignedInt(actual[diff]));
            }
            for (int i = 0; i < t.nodeEnd; i++) {
                integer(b, t.parents[i], step, "parent[" + i + "]");
            }
            for (int i = 0; i < t.proxies.length; i++) {
                b3TreeProxy p = t.proxies[i];
                if (b.getLong() != p.userData || b.getLong() != p.categoryBits) {
                    throw new AssertionError("step=" + step + " proxy data[" + i + "]");
                }
                integer(b, p.node, step, "proxy node[" + i + "]");
                integer(b, p.next, step, "proxy next[" + i + "]");
            }
            int[] moved = new int[t.proxyCount];
            int movedCount = B3PairedTree.gatherMoved(t, moved);
            integer(b, movedCount, step, "moved count");
            for (int i = 0; i < movedCount; i++) {
                integer(b, moved[i], step, "moved[" + i + "]");
            }
            queries(b, t, step);
            B3PairedTree.validate(t);
            if (step % 64 == 0) {
                byte[] saved = new byte[b.getInt()];
                b.get(saved);
                if (!Arrays.equals(saved, B3PairedTree.save(t))) {
                    throw new AssertionError("save bytes step=" + step);
                }
                for (int i = 0; i < 3; i++) {
                    float scale = b.getFloat();
                    byte[] expectedScaled = new byte[b.getInt()];
                    b.get(expectedScaled);
                    b3DynamicTree loaded = B3PairedTree.load(saved, scale);
                    if (!Arrays.equals(expectedScaled, B3PairedTree.save(loaded))) {
                        throw new AssertionError("scaled save bytes step=" + step + " scale=" + scale);
                    }
                }
            }
        }
        if (b.hasRemaining()) {
            throw new AssertionError("trailing bytes");
        }
    }
}
