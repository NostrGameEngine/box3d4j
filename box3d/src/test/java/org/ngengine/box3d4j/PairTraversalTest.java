package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ShapePairKey;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3_bodyTypeCount;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class PairTraversalTest {
    @Test
    void orderedCandidatesMatchAll128NativeBroadPhaseStates() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("pair-traversal.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        assertEquals(128, fixture.getInt());
        int total = 0;
        for (int sample = 0; sample < 128; sample++) {
            assertEquals(sample, fixture.getInt());
            b3DynamicTree[] trees = new b3DynamicTree[3];
            for (int type = 0; type < 3; type++) {
                byte[] blob = new byte[fixture.getInt()];
                fixture.get(blob);
                trees[type] = B3PairedTree.load(blob, 1);
            }
            List<Long> actual = candidates(trees);
            int expectedCount = fixture.getInt();
            assertEquals(expectedCount, actual.size(), "sample=" + sample);
            assertEquals(actual.size(), new HashSet<>(actual).size(), "duplicate pair in sample=" + sample);
            for (int i = 0; i < expectedCount; i++) {
                assertEquals(fixture.getLong(), actual.get(i), "sample=" + sample + " pair=" + i);
            }
            total += expectedCount;
        }
        assertEquals(40672, total);
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void sparseMovedLeavesMatchBruteForceAfterProxyRecycling() {
        b3DynamicTree[] trees = trees();
        Set<Long> expected = new HashSet<>();
        b3DynamicTree dynamic = trees[b3_dynamicBody];
        for (int type = 0; type < b3_bodyTypeCount; type++) {
            b3DynamicTree other = trees[type];
            for (int i = 0; i < dynamic.proxyCapacity; i++) {
                if (dynamic.proxies[i].node == B3_NULL_INDEX) {
                    continue;
                }
                b3TreeNode first = dynamic.nodes[dynamic.proxies[i].node];
                for (int j = 0; j < other.proxyCapacity; j++) {
                    if (other.proxies[j].node == B3_NULL_INDEX || (type == b3_dynamicBody && j <= i)) {
                        continue;
                    }
                    b3TreeNode second = other.nodes[other.proxies[j].node];
                    if (((first.flagIndex | second.flagIndex) & B3PairedTree.MOVED) != 0
                            && b3AABB_Overlaps(first.aabb, second.aabb)) {
                        assertTrue(expected.add(b3ShapePairKey(first.shapeIndex, second.shapeIndex, 0)));
                    }
                }
            }
        }
        List<Long> actual = candidates(trees);
        assertFalse(expected.isEmpty());
        assertEquals(expected.size(), actual.size());
        assertEquals(expected, new HashSet<>(actual));
    }

    @Test
    void reentrantCallbacksExceptionsAndParallelReadersHaveIndependentScratch() throws Exception {
        b3DynamicTree[] trees = trees();
        List<Long> baseline = candidates(trees);
        List<Long> actual = new ArrayList<>();
        boolean[] nested = { false };
        traverse(trees, (int a, int b) -> {
            actual.add(b3ShapePairKey(a, b, 0));
            if (!nested[0]) {
                nested[0] = true;
                assertEquals(baseline, candidates(trees));
            }
        });
        assertEquals(baseline, actual);
        assertThrows(IllegalStateException.class, () -> traverse(trees, (int a, int b) -> {
            throw new IllegalStateException("callback failure");
        }));
        assertEquals(baseline, candidates(trees));
        ExecutorService workers = Executors.newFixedThreadPool(4);
        try {
            List<Future<List<Long>>> results = new ArrayList<>();
            for (int i = 0; i < 4; i++) {
                results.add(workers.submit(() -> candidates(trees)));
            }
            for (Future<List<Long>> result : results) {
                assertEquals(baseline, result.get());
            }
        } finally {
            workers.shutdownNow();
        }
    }

    private static List<Long> candidates(b3DynamicTree[] trees) {
        List<Long> result = new ArrayList<>();
        traverse(trees, (int a, int b) -> result.add(b3ShapePairKey(a, b, 0)));
        return result;
    }

    private static void traverse(b3DynamicTree[] trees, B3PairTraversal.CandidateCallback callback) {
        b3DynamicTree dynamic = trees[b3_dynamicBody];
        B3PairTraversal.Seeds seeds = new B3PairTraversal.Seeds();
        int staticCount = B3PairTraversal.gatherCrossSeeds(dynamic, trees[b3_staticBody], seeds, 0);
        int kinematicCount = B3PairTraversal.gatherCrossSeeds(dynamic, trees[b3_kinematicBody], seeds,
                staticCount);
        for (int i = 0; i < staticCount + kinematicCount; i++) {
            B3PairTraversal.collideCrossPairs(dynamic,
                    trees[i < staticCount ? b3_staticBody : b3_kinematicBody],
                    seeds.first[i], seeds.second[i], callback);
        }
        int[] siblings = new int[dynamic.nodeEnd / 2];
        int movedCount = B3PairTraversal.gatherMovedSiblings(dynamic, siblings);
        for (int i = 0; i < movedCount; i++) {
            B3PairTraversal.collideCrossPairs(dynamic, dynamic, siblings[i], siblings[i] + 1, callback);
        }
    }

    private static b3DynamicTree[] trees() {
        b3DynamicTree[] trees = new b3DynamicTree[3];
        for (int type = 0; type < 3; type++) {
            b3DynamicTree tree = trees[type] = B3PairedTree.create(1);
            int count = type == b3_dynamicBody ? 512 : 128;
            for (int i = 0; i < count; i++) {
                B3PairedTree.createProxy(tree, bounds(i), -1L, 1024 * type + i, false);
            }
            for (int i = 0; i < count; i += 3) {
                B3PairedTree.destroyProxy(tree, i);
            }
            for (int i = 0; i < count / 3; i++) {
                B3PairedTree.createProxy(tree, bounds(i + 32), -1L, 1024 * type + 512 + i, false);
            }
            B3PairedTree.rebuild(tree, true);
            for (int i = 0; i < tree.proxyCapacity; i++) {
                if (tree.proxies[i].node != B3_NULL_INDEX && i % 7 == 0) {
                    B3PairedTree.markMoved(tree, i);
                }
            }
        }
        return trees;
    }

    private static b3AABB bounds(int index) {
        b3Vec3 center = new b3Vec3(index % 16, index / 16, .125f * (index % 3));
        return new b3AABB(b3Sub(center, new b3Vec3(.75f, .75f, .75f)),
                b3Add(center, new b3Vec3(.75f, .75f, .75f)));
    }
}
