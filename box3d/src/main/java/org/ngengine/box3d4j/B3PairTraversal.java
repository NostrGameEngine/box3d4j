package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;

import java.util.Arrays;

/**
 * Cross-subtree broad-phase traversal with disjoint self and cross-tree seeds.
 */
final class B3PairTraversal {
    private static final int CROSS_SEED_COUNT = 64;
    private static final ThreadLocal<ScratchPool> SCRATCH = ThreadLocal.withInitial(ScratchPool::new);

    @FunctionalInterface
    interface CandidateCallback {
        void add(int shapeA, int shapeB);
    }

    static final class Seeds {
        final int[] first = new int[2 * CROSS_SEED_COUNT];
        final int[] second = new int[2 * CROSS_SEED_COUNT];
    }

    private static final class Scratch {
        int[] first = new int[1024];
        int[] second = new int[1024];
        int[] subtree = new int[1024];
        final int[] queueFirst = new int[2 * CROSS_SEED_COUNT];
        final int[] queueSecond = new int[2 * CROSS_SEED_COUNT];

        void ensureCross(int count) {
            if (count <= first.length) {
                return;
            }
            int capacity = Math.max(count, first.length + first.length / 2);
            first = Arrays.copyOf(first, capacity);
            second = Arrays.copyOf(second, capacity);
        }

        void ensureSubtree(int count) {
            if (count > subtree.length) {
                subtree = Arrays.copyOf(subtree, Math.max(count, subtree.length + subtree.length / 2));
            }
        }
    }

    private static final class ScratchPool {
        Scratch[] entries = { new Scratch() };
        int depth;

        Scratch acquire() {
            if (depth == entries.length) {
                entries = Arrays.copyOf(entries, entries.length * 2);
            }
            Scratch scratch = entries[depth];
            if (scratch == null) {
                entries[depth] = scratch = new Scratch();
            }
            depth++;
            return scratch;
        }

        void release() {
            depth--;
        }
    }

    private B3PairTraversal() {
    }

    static int gatherMovedSiblings(b3DynamicTree tree, int[] indices) {
        int count = 0;
        for (int pair = 2; pair < tree.nodeEnd; pair += 2) {
            if (((tree.nodes[pair].flagIndex | tree.nodes[pair + 1].flagIndex) & B3PairedTree.MOVED) != 0) {
                indices[count++] = pair;
            }
        }
        return count;
    }

    static int gatherCrossSeeds(b3DynamicTree first, b3DynamicTree second, Seeds seeds, int offset) {
        ScratchPool pool = SCRATCH.get();
        Scratch scratch = pool.acquire();
        try {
            int mask = 2 * CROSS_SEED_COUNT - 1;
            int head = 0;
            int tail = 0;
            int count = 0;
            if (testPair(first.nodes[0], second.nodes[0])) {
                scratch.queueFirst[tail & mask] = 0;
                scratch.queueSecond[tail++ & mask] = 0;
            }
            while (head < tail && count + (tail - head) + 3 < CROSS_SEED_COUNT) {
                int a = scratch.queueFirst[head & mask];
                int b = scratch.queueSecond[head++ & mask];
                b3TreeNode nodeA = first.nodes[a];
                b3TreeNode nodeB = second.nodes[b];
                if (nodeA.leaf() || nodeB.leaf()) {
                    seeds.first[offset + count] = a;
                    seeds.second[offset + count++] = b;
                    continue;
                }
                int pairA = nodeA.index();
                int pairB = nodeB.index();
                for (int i = 0; i < 2; i++) {
                    for (int j = 0; j < 2; j++) {
                        if (testPair(first.nodes[pairA + i], second.nodes[pairB + j])) {
                            scratch.queueFirst[tail & mask] = pairA + i;
                            scratch.queueSecond[tail++ & mask] = pairB + j;
                        }
                    }
                }
            }
            while (head < tail) {
                seeds.first[offset + count] = scratch.queueFirst[head & mask];
                seeds.second[offset + count++] = scratch.queueSecond[head++ & mask];
            }
            return count;
        } finally {
            pool.release();
        }
    }

    static void collideCrossPairs(b3DynamicTree first, b3DynamicTree second, int rootA, int rootB,
            CandidateCallback callback) {
        if (callback == null) {
            throw new IllegalArgumentException("candidate callback is required");
        }
        ScratchPool pool = SCRATCH.get();
        Scratch scratch = pool.acquire();
        try {
            int count = visit(first.nodes, second.nodes, first.nodes[rootA], second.nodes[rootB], scratch, 0,
                    callback);
            while (count > 0) {
                count--;
                int pairA = scratch.first[count];
                int pairB = scratch.second[count];
                for (int i = 0; i < 2; i++) {
                    for (int j = 0; j < 2; j++) {
                        count = visit(first.nodes, second.nodes, first.nodes[pairA + i],
                                second.nodes[pairB + j], scratch, count, callback);
                    }
                }
            }
        } finally {
            pool.release();
        }
    }

    private static int visit(b3TreeNode[] first, b3TreeNode[] second, b3TreeNode nodeA, b3TreeNode nodeB,
            Scratch scratch, int count, CandidateCallback callback) {
        if (!testPair(nodeA, nodeB)) {
            return count;
        }
        if (nodeA.leaf() && nodeB.leaf()) {
            add(nodeA.shapeIndex, nodeB.shapeIndex, callback);
        } else if (nodeA.leaf()) {
            collideProxyAndSubtree(nodeA, second, nodeB.index(), scratch, callback);
        } else if (nodeB.leaf()) {
            collideProxyAndSubtree(nodeB, first, nodeA.index(), scratch, callback);
        } else {
            scratch.ensureCross(count + 1);
            scratch.first[count] = nodeA.index();
            scratch.second[count++] = nodeB.index();
        }
        return count;
    }

    private static void collideProxyAndSubtree(b3TreeNode proxy, b3TreeNode[] nodes, int pair,
            Scratch scratch, CandidateCallback callback) {
        int mark = proxy.flagIndex & B3PairedTree.MOVED;
        int count = 1;
        scratch.subtree[0] = pair;
        while (count > 0) {
            pair = scratch.subtree[--count];
            for (int i = 0; i < 2; i++) {
                b3TreeNode node = nodes[pair + i];
                if (((node.flagIndex | mark) & B3PairedTree.MOVED) == 0
                        || !b3AABB_Overlaps(proxy.aabb, node.aabb)) {
                    continue;
                }
                if (node.leaf()) {
                    add(proxy.shapeIndex, node.shapeIndex, callback);
                } else {
                    scratch.ensureSubtree(count + 1);
                    scratch.subtree[count++] = node.index();
                }
            }
        }
    }

    private static boolean testPair(b3TreeNode first, b3TreeNode second) {
        return ((first.flagIndex | second.flagIndex) & B3PairedTree.MOVED) != 0
                && b3AABB_Overlaps(first.aabb, second.aabb);
    }

    private static void add(int first, int second, CandidateCallback callback) {
        callback.add(Math.min(first, second), Math.max(first, second));
    }
}
