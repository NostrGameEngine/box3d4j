package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3AABB_Center;
import static org.ngengine.box3d4j.B3.b3AABB_Contains;
import static org.ngengine.box3d4j.B3.b3AABB_Extents;
import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;
import static org.ngengine.box3d4j.B3.b3Abs;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Clamp;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3IsValidAABB;
import static org.ngengine.box3d4j.B3.b3IsValidFloat;
import static org.ngengine.box3d4j.B3.b3Max;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3Min;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Sub;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;

/**
 * Paired nodes, proxy storage and queries for upstream dynamic trees and compounds.
 */
final class B3PairedTree {
    private static final ThreadLocal<QueryScratchPool> QUERY_SCRATCH = ThreadLocal
            .withInitial(QueryScratchPool::new);

    private static final class QueryScratch {
        int[] nodes = new int[1024];
        float[] distances = new float[1024];
        final b3TreeNode[] hits = new b3TreeNode[2];

        void ensureCapacity(int count) {
            if (count <= nodes.length) {
                return;
            }
            int capacity = Math.max(count, nodes.length + nodes.length / 2);
            nodes = Arrays.copyOf(nodes, capacity);
            distances = Arrays.copyOf(distances, capacity);
        }
    }

    private static final class QueryScratchPool {
        QueryScratch[] entries = { new QueryScratch(), new QueryScratch() };
        int depth;

        QueryScratch acquire() {
            if (depth == entries.length) {
                entries = Arrays.copyOf(entries, entries.length * 2);
            }
            QueryScratch scratch = entries[depth];
            if (scratch == null) {
                entries[depth] = scratch = new QueryScratch();
            }
            depth++;
            return scratch;
        }

        void release() {
            depth--;
        }
    }

    static final long VERSION = 0x1d6f4c2a73b80e91L;
    static final int LEAF = 1 << 31;
    static final int MOVED = 1 << 30;
    static final int INDEX_MASK = ~(LEAF | MOVED);
    static final int EMPTY = INDEX_MASK | LEAF;

    static final class Storage {
        int[] rebuildStack = new int[0];
        final b3TreeNode insertionLeaf = new b3TreeNode(new b3AABB(), 0, 0);
    }

    static b3DynamicTree create(int count) {
        b3DynamicTree tree = new b3DynamicTree();
        initialize(tree, count);
        return tree;
    }

    static void initialize(b3DynamicTree tree, int count) {
        tree.version = VERSION;
        tree.workspace = new Storage();
        tree.nodeEnd = 2;
        tree.pairFreeList = -1;
        tree.proxyFreeList = 0;
        tree.proxyCount = 0;
        tree.dfsOrdered = true;
        tree.leafNodes = new b3TreeNode[0];
        tree.leafCenters = new b3Vec3[0];
        tree.nodes = newNodes(2 * Math.max(count, 16));
        tree.nodeCapacity = tree.nodes.length;
        tree.parents = new int[tree.nodes.length];
        tree.parents[0] = -1;
        tree.parents[1] = -1;
        makeEmpty(tree.nodes[0]);
        makeEmpty(tree.nodes[1]);
        tree.proxies = new b3TreeProxy[Math.max(count, 16)];
        tree.proxyCapacity = tree.proxies.length;
        for (int i = 0; i < tree.proxies.length; i++) {
            tree.proxies[i] = new b3TreeProxy();
            tree.proxies[i].next = i + 1 < tree.proxies.length ? i + 1 : -1;
        }
    }

    static b3TreeNode[] build(b3AABB[] boxes) {
        if (boxes == null || boxes.length == 0) {
            throw new IllegalArgumentException("tree requires at least one leaf");
        }
        b3DynamicTree tree = create(boxes.length);
        for (int i = 0; i < boxes.length; i++) {
            if (boxes[i] == null || !b3IsValidAABB(boxes[i])) {
                throw new IllegalArgumentException("invalid tree bounds");
            }
            createProxy(tree, boxes[i], -1L, i, false);
        }
        rebuild(tree, true);
        return Arrays.copyOf(tree.nodes, tree.nodeEnd);
    }

    static int createProxy(b3DynamicTree tree, b3AABB box, long categoryBits, long userData, boolean moved) {
        if (!b3IsValidAABB(box)) {
            throw new IllegalArgumentException("invalid proxy bounds");
        }
        if (tree.proxyFreeList == -1) {
            int old = tree.proxies.length;
            int capacity = old + Math.max(old >> 1, 1);
            tree.proxies = Arrays.copyOf(tree.proxies, capacity);
            tree.proxyCapacity = capacity;
            for (int i = old; i < capacity; i++) {
                tree.proxies[i] = new b3TreeProxy();
                tree.proxies[i].next = i + 1 < capacity ? i + 1 : -1;
            }
            tree.proxyFreeList = old;
        }
        int id = tree.proxyFreeList;
        tree.proxyFreeList = tree.proxies[id].next;
        b3TreeProxy proxy = tree.proxies[id];
        proxy.node = -1;
        proxy.next = -1;
        proxy.categoryBits = categoryBits;
        proxy.userData = userData;
        tree.proxyCount++;
        insert(tree, box, id, moved, true);
        return id;
    }

    private static b3TreeProxy proxy(b3DynamicTree tree, int id) {
        if (id < 0 || id >= tree.proxies.length || tree.proxies[id].node == -1) {
            throw new IllegalArgumentException("invalid proxy id");
        }
        return tree.proxies[id];
    }

    static void destroyProxy(b3DynamicTree tree, int id) {
        b3TreeProxy proxy = proxy(tree, id);
        removeLeaf(tree, id);
        proxy.node = -1;
        proxy.next = tree.proxyFreeList;
        tree.proxyFreeList = id;
        tree.proxyCount--;
    }

    static void moveProxy(b3DynamicTree tree, int id, b3AABB bounds, boolean moved) {
        proxy(tree, id);
        if (!b3IsValidAABB(bounds)) {
            throw new IllegalArgumentException("invalid proxy bounds");
        }
        removeLeaf(tree, id);
        insert(tree, bounds, id, moved, false);
    }

    private static void removeLeaf(b3DynamicTree tree, int id) {
        int leaf = tree.proxies[id].node;
        if (leaf == 0) {
            makeEmpty(tree.nodes[0]);
            return;
        }
        int parent = tree.parents[leaf];
        tree.nodes[parent].copyFrom(tree.nodes[leaf ^ 1]);
        linkChildren(tree, parent);
        int pair = leaf & ~1;
        makeEmpty(tree.nodes[pair]);
        makeEmpty(tree.nodes[pair + 1]);
        tree.parents[pair] = tree.pairFreeList;
        tree.parents[pair + 1] = -1;
        tree.pairFreeList = pair;
        for (int index = tree.parents[parent]; index != -1; index = tree.parents[index]) {
            internal(tree, index, tree.nodes[index].index());
        }
    }

    static void enlargeProxy(b3DynamicTree tree, int id, b3AABB bounds) {
        b3TreeProxy proxy = proxy(tree, id);
        if (!b3IsValidAABB(bounds) || b3AABB_Contains(tree.nodes[proxy.node].aabb, bounds)) {
            throw new IllegalArgumentException("proxy must enlarge its bounds");
        }
        b3TreeNode node = tree.nodes[proxy.node];
        node.setBounds(bounds);
        node.flagIndex |= MOVED;
        int index = tree.parents[proxy.node];
        while (index != -1) {
            node = tree.nodes[index];
            boolean changed = !b3AABB_Contains(node.aabb, bounds);
            enlargeInto(node.aabb, bounds);
            node.flagIndex |= MOVED;
            index = tree.parents[index];
            if (!changed) {
                break;
            }
        }
        for (; index != -1; index = tree.parents[index]) {
            node = tree.nodes[index];
            if ((node.flagIndex & MOVED) != 0) {
                break;
            }
            node.flagIndex |= MOVED;
        }
    }

    static void markMoved(b3DynamicTree tree, int id) {
        for (int index = proxy(tree, id).node; index != -1; index = tree.parents[index]) {
            tree.nodes[index].flagIndex |= MOVED;
        }
    }

    static void markMovedConcurrent(b3DynamicTree tree, int id, b3AABB bounds) {
        if (!b3IsValidAABB(bounds)) {
            throw new IllegalArgumentException("invalid proxy bounds");
        }
        b3TreeProxy proxy = proxy(tree, id);
        b3TreeNode leaf = tree.nodes[proxy.node];
        leaf.setBounds(bounds);
        leaf.flagIndex |= MOVED;
        for (int index = tree.parents[proxy.node]; index != -1; index = tree.parents[index]) {
            b3TreeNode node = tree.nodes[index];
            if ((B3TreeNodeFlags.get(node) & MOVED) != 0) {
                break;
            }
            if ((B3TreeNodeFlags.getAndOr(node, MOVED) & MOVED) != 0) {
                break;
            }
        }
    }

    static void clearMoved(b3DynamicTree tree) {
        if ((tree.nodes[0].flagIndex & MOVED) == 0) {
            return;
        }
        int[] stack = new int[tree.nodeEnd];
        int count = 1;
        while (count > 0) {
            b3TreeNode node = tree.nodes[stack[--count]];
            if ((node.flagIndex & MOVED) == 0) {
                continue;
            }
            node.flagIndex &= ~MOVED;
            if (!node.leaf()) {
                stack[count++] = node.index();
                stack[count++] = node.index() + 1;
            }
        }
    }

    static void refit(b3DynamicTree tree) {
        if ((tree.nodes[0].flagIndex & MOVED) == 0) {
            return;
        }
        if (!tree.dfsOrdered) {
            refitSubtree(tree, 0);
            return;
        }
        for (int i = tree.nodeEnd - 1; i >= 0; i--) {
            b3TreeNode node = tree.nodes[i];
            if ((node.flagIndex & (LEAF | MOVED)) == MOVED) {
                unionInto(node.aabb, tree.nodes[node.index()].aabb, tree.nodes[node.index() + 1].aabb);
            }
        }
    }

    private static void refitSubtree(b3DynamicTree tree, int index) {
        b3TreeNode node = tree.nodes[index];
        if (node.leaf() || (node.flagIndex & MOVED) == 0) {
            return;
        }
        refitSubtree(tree, node.index());
        refitSubtree(tree, node.index() + 1);
        unionInto(node.aabb, tree.nodes[node.index()].aabb, tree.nodes[node.index() + 1].aabb);
    }

    static int gatherMoved(b3DynamicTree tree, int[] output) {
        if ((tree.nodes[0].flagIndex & MOVED) == 0) {
            return 0;
        }
        if (tree.nodes[0].leaf()) {
            output[0] = tree.nodes[0].index();
            return 1;
        }
        int[] stack = new int[tree.nodeEnd];
        int stackCount = 1;
        int count = 0;
        stack[0] = tree.nodes[0].index();
        while (stackCount > 0) {
            int pair = stack[--stackCount];
            for (int i = 0; i < 2; i++) {
                b3TreeNode node = tree.nodes[pair + i];
                if ((node.flagIndex & MOVED) == 0) {
                    continue;
                }
                if (node.leaf()) {
                    output[count++] = node.index();
                } else {
                    stack[stackCount++] = node.index();
                }
            }
        }
        return count;
    }

    static b3TreeStats query(b3DynamicTree tree, b3AABB bounds, long mask, boolean requireAll,
            b3TreeQueryCallbackFcn callback, Object context) {
        if (callback == null) {
            throw new IllegalArgumentException("tree query callback is required");
        }
        b3TreeStats stats = new b3TreeStats();
        if (tree.nodes[0].flagIndex == EMPTY) {
            return stats;
        }
        QueryScratchPool pool = QUERY_SCRATCH.get();
        QueryScratch scratch = pool.acquire();
        try {
            int[] stack = scratch.nodes;
            int count = 1;
            stack[0] = tree.nodes[0].leaf() ? 0 : tree.nodes[0].index();
            while (count > 0) {
                int pair = stack[--count];
                stats.nodeVisits++;
                for (int i = 0; i < 2; i++) {
                    b3TreeNode node = tree.nodes[pair + i];
                    if (!b3AABB_Overlaps(bounds, node.aabb)) {
                        continue;
                    }
                    if (node.leaf()) {
                        int id = node.index();
                        if (!category(tree, id, mask, requireAll)) {
                            continue;
                        }
                        boolean proceed = callback.invoke(id, userData(tree, node), context);
                        stats.leafVisits++;
                        if (!proceed) {
                            return stats;
                        }
                    } else {
                        if (count == stack.length) {
                            scratch.ensureCapacity(count + 1);
                            stack = scratch.nodes;
                        }
                        stack[count++] = node.index();
                    }
                }
            }
            return stats;
        } finally {
            pool.release();
        }
    }

    static b3TreeStats queryClosest(b3DynamicTree tree, b3Vec3 point, long mask, boolean requireAll,
            b3TreeQueryClosestCallbackFcn callback,
            Object context, float[] minimum) {
        if (callback == null || minimum == null || minimum.length == 0) {
            throw new IllegalArgumentException("closest query callback and distance output are required");
        }
        b3TreeStats stats = new b3TreeStats();
        if (tree.nodes[0].flagIndex == EMPTY) {
            return stats;
        }
        QueryScratchPool pool = QUERY_SCRATCH.get();
        QueryScratch scratch = pool.acquire();
        try {
            int[] stack = scratch.nodes;
            float[] distances = scratch.distances;
            int rootPair = tree.nodes[0].leaf() ? 0 : tree.nodes[0].index();
            int count = 0;
            float first = distanceSquared(point, tree.nodes[rootPair].aabb);
            if (rootPair == 0) {
                stack[count] = 0;
                distances[count++] = first;
            } else {
                float second = distanceSquared(point, tree.nodes[rootPair + 1].aabb);
                if (second < first) {
                    stack[count] = rootPair;
                    distances[count++] = first;
                    stack[count] = rootPair + 1;
                    distances[count++] = second;
                } else {
                    stack[count] = rootPair + 1;
                    distances[count++] = second;
                    stack[count] = rootPair;
                    distances[count++] = first;
                }
            }
            float min = minimum[0];
            while (count > 0) {
                int index = stack[--count];
                float distance = distances[count];
                b3TreeNode node = tree.nodes[index];
                stats.nodeVisits++;
                if (distance >= min) {
                    continue;
                }
                if (node.leaf()) {
                    int id = node.index();
                    if (!category(tree, id, mask, requireAll)) {
                        continue;
                    }
                    float value = callback.invoke(min, id, userData(tree, node), context);
                    if (value < min) {
                        min = value;
                    }
                    stats.leafVisits++;
                } else {
                    if (count + 2 > stack.length) {
                        scratch.ensureCapacity(count + 2);
                        stack = scratch.nodes;
                        distances = scratch.distances;
                    }
                    int pair = node.index();
                    first = distanceSquared(point, tree.nodes[pair].aabb);
                    float second = distanceSquared(point, tree.nodes[pair + 1].aabb);
                    if (second < first) {
                        stack[count] = pair;
                        distances[count++] = first;
                        stack[count] = pair + 1;
                        distances[count++] = second;
                    } else {
                        stack[count] = pair + 1;
                        distances[count++] = second;
                        stack[count] = pair;
                        distances[count++] = first;
                    }
                }
            }
            minimum[0] = min;
            return stats;
        } finally {
            pool.release();
        }
    }

    static b3TreeStats rayCast(b3DynamicTree tree, b3RayCastInput input, long mask, boolean requireAll,
            b3TreeRayCastCallbackFcn callback, Object context) {
        if (callback == null) {
            throw new IllegalArgumentException("tree ray-cast callback is required");
        }
        return cast(tree, null, input.origin, input.translation, input.maxFraction, mask, requireAll,
                callback, null, context);
    }

    static b3TreeStats boxCast(b3DynamicTree tree, b3BoxCastInput input, long mask, boolean requireAll,
            b3TreeBoxCastCallbackFcn callback, Object context) {
        if (callback == null) {
            throw new IllegalArgumentException("tree box-cast callback is required");
        }
        return cast(tree, input.box, b3AABB_Center(input.box), input.translation, input.maxFraction, mask,
                requireAll, null, callback, context);
    }

    private static b3TreeStats cast(b3DynamicTree tree, b3AABB box, b3Vec3 origin, b3Vec3 translation,
            float fraction,
            long mask, boolean requireAll, b3TreeRayCastCallbackFcn rayCallback,
            b3TreeBoxCastCallbackFcn boxCallback, Object context) {
        b3TreeStats stats = new b3TreeStats();
        if (tree.nodes[0].flagIndex == EMPTY) {
            return stats;
        }
        QueryScratchPool pool = QUERY_SCRATCH.get();
        QueryScratch scratch = pool.acquire();
        try {
            b3Vec3 start = origin.copy();
            b3Vec3 delta = translation.copy();
            b3Vec3 extension = box == null ? new b3Vec3() : b3AABB_Extents(box);
            b3AABB bounds = castBounds(box, start, delta, fraction);
            int[] stack = scratch.nodes;
            b3TreeNode[] hits = scratch.hits;
            int count = 1;
            stack[0] = tree.nodes[0].leaf() ? 0 : tree.nodes[0].index();
            b3RayCastInput ray = new b3RayCastInput(start, delta, fraction);
            b3BoxCastInput sweep = box == null ? null : new b3BoxCastInput(box, delta, fraction);
            while (count > 0) {
                int pair = stack[--count];
                int hitCount = 0;
                stats.nodeVisits++;
                for (int i = 0; i < 2; i++) {
                    b3TreeNode node = tree.nodes[pair + i];
                    if (!b3AABB_Overlaps(bounds, node.aabb)) {
                        continue;
                    }
                    b3Vec3 lower = box == null ? node.aabb.lowerBound
                            : b3Sub(node.aabb.lowerBound, extension);
                    b3Vec3 upper = box == null ? node.aabb.upperBound
                            : b3Add(node.aabb.upperBound, extension);
                    if (!rayBounds(lower, upper, start, delta)) {
                        continue;
                    }
                    hits[hitCount++] = node;
                }
                if (hitCount == 2 && !hits[0].leaf() && !hits[1].leaf()
                        && b3DistanceSquared(b3AABB_Center(hits[0].aabb),
                                start) < b3DistanceSquared(b3AABB_Center(hits[1].aabb), start)) {
                    b3TreeNode swap = hits[0];
                    hits[0] = hits[1];
                    hits[1] = swap;
                }
                for (int i = 0; i < hitCount; i++) {
                    b3TreeNode node = hits[i];
                    if (node.leaf()) {
                        int id = node.index();
                        if (!category(tree, id, mask, requireAll)) {
                            continue;
                        }
                        float value;
                        if (box == null) {
                            ray.maxFraction = fraction;
                            value = rayCallback.invoke(ray, id, userData(tree, node), context);
                        } else {
                            sweep.maxFraction = fraction;
                            value = boxCallback.invoke(sweep, id, userData(tree, node), context);
                        }
                        stats.leafVisits++;
                        if (value == 0) {
                            return stats;
                        }
                        if (0 < value && (box == null ? value <= fraction : value < fraction)) {
                            fraction = value;
                            bounds = castBounds(box, start, delta, fraction);
                        }
                    } else {
                        if (count == stack.length) {
                            scratch.ensureCapacity(count + 1);
                            stack = scratch.nodes;
                        }
                        stack[count++] = node.index();
                    }
                }
            }
            return stats;
        } finally {
            pool.release();
        }
    }

    private static boolean category(b3DynamicTree tree, int id, long mask, boolean requireAll) {
        if (tree.proxies == null) {
            return true;
        }
        long category = tree.proxies[id].categoryBits;
        return requireAll ? (category & mask) == mask : (category & mask) != 0;
    }

    private static long userData(b3DynamicTree tree, b3TreeNode node) {
        return tree.proxies == null ? Integer.toUnsignedLong(node.rawValue())
                : tree.proxies[node.index()].userData;
    }

    private static float distanceSquared(b3Vec3 point, b3AABB bounds) {
        b3Vec3 delta = b3Sub(point, b3Clamp(point, bounds.lowerBound, bounds.upperBound));
        return b3Dot(delta, delta);
    }

    private static b3AABB castBounds(b3AABB box, b3Vec3 origin, b3Vec3 delta, float fraction) {
        if (box == null) {
            b3Vec3 end = b3MulAdd(origin, fraction, delta);
            return new b3AABB(b3Min(origin, end), b3Max(origin, end));
        }
        b3Vec3 shift = b3MulSV(fraction, delta);
        return new b3AABB(b3Min(box.lowerBound, b3Add(box.lowerBound, shift)),
                b3Max(box.upperBound, b3Add(box.upperBound, shift)));
    }

    private static boolean rayBounds(b3Vec3 lower, b3Vec3 upper, b3Vec3 origin, b3Vec3 delta) {
        b3Vec3 center = b3MulSV(.5f, b3Add(lower, upper));
        b3Vec3 extent = b3Sub(upper, center);
        b3Vec3 start = b3Sub(origin, center);
        b3Vec3 separation = b3Abs(b3Cross(delta, start));
        b3Vec3 absolute = b3Abs(delta);
        return separation.x - (absolute.y * extent.z + absolute.z * extent.y) <= 0
                && separation.y - (absolute.z * extent.x + absolute.x * extent.z) <= 0
                && separation.z - (absolute.x * extent.y + absolute.y * extent.x) <= 0;
    }

    static byte[] write(b3TreeNode[] nodes) {
        ByteBuffer bytes = ByteBuffer.allocate(Math.multiplyExact(nodes.length, 32))
                .order(ByteOrder.LITTLE_ENDIAN);
        for (b3TreeNode node : nodes) {
            bytes.putFloat(node.aabb.lowerBound.x).putFloat(node.aabb.lowerBound.y)
                    .putFloat(node.aabb.lowerBound.z);
            bytes.putFloat(node.aabb.upperBound.x).putFloat(node.aabb.upperBound.y)
                    .putFloat(node.aabb.upperBound.z);
            bytes.putInt(node.flagIndex).putInt(node.rawValue());
        }
        return bytes.array();
    }

    static byte[] save(b3DynamicTree tree) {
        long size = 112L + 36L * tree.nodeEnd + 24L * tree.proxies.length;
        if (size > Integer.MAX_VALUE) {
            throw new IllegalArgumentException("tree file exceeds the native size limit");
        }
        ByteBuffer bytes = ByteBuffer.allocate((int) size).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, VERSION);
        bytes.putInt(32, tree.nodeEnd);
        bytes.putInt(36, tree.nodeEnd);
        bytes.putInt(40, tree.pairFreeList);
        bytes.putInt(44, tree.proxyCount);
        bytes.putInt(48, tree.proxies.length);
        bytes.putInt(52, tree.proxyFreeList);
        bytes.put(108, (byte) (tree.dfsOrdered ? 1 : 0));
        bytes.position(112);
        bytes.put(write(Arrays.copyOf(tree.nodes, tree.nodeEnd)));
        for (int i = 0; i < tree.nodeEnd; i++) {
            bytes.putInt(tree.parents[i]);
        }
        for (b3TreeProxy proxy : tree.proxies) {
            bytes.putLong(proxy.userData).putLong(proxy.categoryBits).putInt(proxy.node).putInt(proxy.next);
        }
        return bytes.array();
    }

    static b3DynamicTree load(byte[] source, float scale) {
        if (source == null || source.length < 112 || !b3IsValidFloat(scale) || scale < 0) {
            throw new IllegalArgumentException("invalid tree file or scale");
        }
        ByteBuffer bytes = ByteBuffer.wrap(source).order(ByteOrder.LITTLE_ENDIAN);
        if (bytes.getLong(0) != VERSION) {
            throw new IllegalArgumentException("unsupported dynamic-tree version");
        }
        int end = bytes.getInt(32);
        int capacity = bytes.getInt(36);
        int proxyCapacity = bytes.getInt(48);
        int count = bytes.getInt(44);
        int order = Byte.toUnsignedInt(bytes.get(108));
        long size = 112L + 36L * capacity + 24L * proxyCapacity;
        if (end < 2 || (end & 1) != 0 || capacity < end || (capacity & 1) != 0 || proxyCapacity < 1
                || count < 0 || count > proxyCapacity || order > 1 || size != source.length) {
            throw new IllegalArgumentException("invalid dynamic-tree capacities");
        }
        b3DynamicTree tree = create(0);
        tree.nodeEnd = end;
        tree.nodes = new b3TreeNode[capacity];
        tree.nodeCapacity = capacity;
        tree.parents = new int[capacity];
        tree.proxies = new b3TreeProxy[proxyCapacity];
        tree.proxyCapacity = proxyCapacity;
        tree.pairFreeList = bytes.getInt(40);
        tree.proxyCount = count;
        tree.proxyFreeList = bytes.getInt(52);
        tree.dfsOrdered = order != 0;
        bytes.position(112);
        for (int i = 0; i < capacity; i++) {
            b3Vec3 lower = new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
            b3Vec3 upper = new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
            int flag = bytes.getInt();
            int value = bytes.getInt();
            if (flag != EMPTY) {
                lower = b3MulSV(scale, lower);
                upper = b3MulSV(scale, upper);
            }
            tree.nodes[i] = new b3TreeNode(new b3AABB(lower, upper), flag, value);
        }
        for (int i = 0; i < capacity; i++) {
            tree.parents[i] = bytes.getInt();
        }
        for (int i = 0; i < proxyCapacity; i++) {
            b3TreeProxy proxy = new b3TreeProxy();
            proxy.userData = bytes.getLong();
            proxy.categoryBits = bytes.getLong();
            proxy.node = bytes.getInt();
            proxy.next = bytes.getInt();
            tree.proxies[i] = proxy;
        }
        validate(tree);
        return tree;
    }

    static void validate(b3DynamicTree tree) {
        if (tree.nodeEnd < 2 || (tree.nodeEnd & 1) != 0 || tree.nodeEnd > tree.nodes.length
                || tree.parents[0] != -1
                || tree.nodes[1].flagIndex != EMPTY || tree.proxyCount < 0
                || tree.proxyCount > tree.proxies.length) {
            invalidTree();
        }
        byte[] status = new byte[tree.nodeEnd];
        status[1] = 3;
        boolean[] proxySeen = new boolean[tree.proxies.length];
        int freePairs = 0;
        for (int pair = tree.pairFreeList; pair != -1; pair = tree.parents[pair]) {
            if (pair < 2 || (pair & 1) != 0 || pair >= tree.nodeEnd || status[pair] != 0
                    || tree.nodes[pair].flagIndex != EMPTY || tree.nodes[pair + 1].flagIndex != EMPTY) {
                invalidTree();
            }
            status[pair] = status[pair + 1] = 3;
            freePairs++;
        }
        int freeProxies = 0;
        for (int id = tree.proxyFreeList; id != -1; id = tree.proxies[id].next) {
            if (id < 0 || id >= tree.proxies.length || proxySeen[id] || tree.proxies[id].node != -1) {
                invalidTree();
            }
            proxySeen[id] = true;
            freeProxies++;
        }
        if (tree.proxyCount + freeProxies != tree.proxies.length
                || tree.nodeEnd != 2 * Math.max(tree.proxyCount, 1) + 2 * freePairs) {
            invalidTree();
        }
        if (tree.proxyCount == 0) {
            if (tree.nodes[0].flagIndex != EMPTY) {
                invalidTree();
            }
            status[0] = 3;
        } else {
            int[] stack = new int[tree.nodeEnd];
            int count = 1;
            int leaves = 0;
            status[0] = 1;
            while (count > 0) {
                int item = stack[--count];
                if (item < 0) {
                    int index = ~item;
                    b3TreeNode node = tree.nodes[index];
                    b3TreeNode first = tree.nodes[node.index()];
                    b3TreeNode second = tree.nodes[node.index() + 1];
                    if (node.height() != 1 + Math.max(first.height(), second.height())
                            || (node.flagIndex & MOVED) != ((first.flagIndex | second.flagIndex) & MOVED)) {
                        invalidTree();
                    }
                    status[index] = 2;
                    continue;
                }
                b3TreeNode node = tree.nodes[item];
                if (node.flagIndex == EMPTY || !b3IsValidAABB(node.aabb)) {
                    invalidTree();
                }
                if (node.leaf()) {
                    int id = node.index();
                    if (id >= tree.proxies.length || proxySeen[id] || tree.proxies[id].node != item
                            || (int) tree.proxies[id].userData != node.rawValue()) {
                        invalidTree();
                    }
                    proxySeen[id] = true;
                    status[item] = 2;
                    leaves++;
                } else {
                    int pair = node.index();
                    if (pair < 2 || (pair & 1) != 0 || pair >= tree.nodeEnd || tree.parents[pair] != item
                            || tree.parents[pair + 1] != item || (tree.dfsOrdered && pair <= item)
                            || status[pair] != 0 || status[pair + 1] != 0) {
                        invalidTree();
                    }
                    status[pair] = status[pair + 1] = 1;
                    if (count + 3 > stack.length) {
                        invalidTree();
                    }
                    stack[count++] = ~item;
                    stack[count++] = pair;
                    stack[count++] = pair + 1;
                }
            }
            if (leaves != tree.proxyCount) {
                invalidTree();
            }
        }
        for (byte node : status) {
            if (node != 2 && node != 3) {
                invalidTree();
            }
        }
        for (boolean seen : proxySeen) {
            if (!seen) {
                invalidTree();
            }
        }
    }

    private static void invalidTree() {
        throw new IllegalArgumentException("invalid dynamic-tree topology or free lists");
    }

    static int byteCount(b3DynamicTree tree) {
        return 112 + 36 * tree.nodes.length + 24 * tree.proxies.length
                + (tree.swapNodes != null ? 32 * tree.nodes.length : 0) + 76 * tree.rebuildCapacity;
    }

    private static b3TreeNode[] newNodes(int count) {
        b3TreeNode[] nodes = new b3TreeNode[count];
        for (int i = 0; i < count; i++) {
            nodes[i] = new b3TreeNode(new b3AABB(), 0, 0);
        }
        return nodes;
    }

    private static void makeEmpty(b3TreeNode node) {
        node.aabb.lowerBound.set(Float.POSITIVE_INFINITY, Float.POSITIVE_INFINITY, Float.POSITIVE_INFINITY);
        node.aabb.upperBound.set(Float.NEGATIVE_INFINITY, Float.NEGATIVE_INFINITY, Float.NEGATIVE_INFINITY);
        node.flagIndex = EMPTY;
        node.setRawValue(0);
    }

    private static int pair(b3DynamicTree tree, int parent) {
        if (tree.pairFreeList != -1) {
            int pair = tree.pairFreeList;
            tree.pairFreeList = tree.parents[pair];
            tree.parents[pair] = parent;
            tree.parents[pair + 1] = parent;
            return pair;
        }
        if (tree.nodeEnd + 2 > tree.nodes.length) {
            int capacity = tree.nodes.length + (tree.nodes.length >> 1);
            capacity += capacity & 1;
            int oldCapacity = tree.nodes.length;
            tree.nodes = Arrays.copyOf(tree.nodes, capacity);
            tree.nodeCapacity = capacity;
            for (int i = oldCapacity; i < capacity; i++) {
                tree.nodes[i] = new b3TreeNode(new b3AABB(), 0, 0);
            }
            tree.parents = Arrays.copyOf(tree.parents, capacity);
            tree.swapNodes = null;
        }
        int pair = tree.nodeEnd;
        tree.nodeEnd += 2;
        tree.parents[pair] = parent;
        tree.parents[pair + 1] = parent;
        return pair;
    }

    private static void internal(b3DynamicTree tree, int index, int pair) {
        b3TreeNode first = tree.nodes[pair];
        b3TreeNode second = tree.nodes[pair + 1];
        b3TreeNode node = tree.nodes[index];
        unionInto(node.aabb, first.aabb, second.aabb);
        node.flagIndex = pair | ((first.flagIndex | second.flagIndex) & MOVED);
        node.setRawValue(1 + Math.max(first.height(), second.height()));
    }

    private static void linkChildren(b3DynamicTree tree, int index) {
        b3TreeNode node = tree.nodes[index];
        if (node.leaf()) {
            tree.proxies[node.index()].node = index;
        } else {
            tree.parents[node.index()] = index;
            tree.parents[node.index() + 1] = index;
        }
    }

    private static void insert(b3DynamicTree tree, b3AABB box, int id, boolean moved, boolean shouldRotate) {
        b3TreeNode leaf = tree.workspace.insertionLeaf;
        leaf.setBounds(box);
        leaf.flagIndex = id | LEAF | (moved ? MOVED : 0);
        leaf.setRawValue((int) tree.proxies[id].userData);
        if (tree.nodes[0].flagIndex == EMPTY) {
            tree.nodes[0].copyFrom(leaf);
            tree.proxies[id].node = 0;
            return;
        }
        int sibling = bestSibling(tree, box);
        int pair = pair(tree, sibling);
        tree.nodes[pair].copyFrom(tree.nodes[sibling]);
        tree.nodes[pair + 1].copyFrom(leaf);
        linkChildren(tree, pair);
        tree.proxies[id].node = pair + 1;
        internal(tree, sibling, pair);
        if (!isOrdered(tree, sibling) || !isOrdered(tree, pair)) {
            tree.dfsOrdered = false;
        }
        for (int index = sibling; index != -1; index = tree.parents[index]) {
            if (shouldRotate) {
                rotate(tree, index);
            }
            internal(tree, index, tree.nodes[index].index());
        }
    }

    private static boolean isOrdered(b3DynamicTree tree, int index) {
        return tree.nodes[index].leaf() || index < tree.nodes[index].index();
    }

    private static int bestSibling(b3DynamicTree tree, b3AABB box) {
        if (tree.nodes[0].leaf()) {
            return 0;
        }
        float centerX = .5f * (box.lowerBound.x + box.upperBound.x);
        float centerY = .5f * (box.lowerBound.y + box.upperBound.y);
        float centerZ = .5f * (box.lowerBound.z + box.upperBound.z);
        float area = area(box);
        float base = area(tree.nodes[0].aabb);
        float direct = unionArea(tree.nodes[0].aabb, box);
        float inherited = 0;
        int best = 0;
        int index = 0;
        float bestCost = direct;
        for (;;) {
            int first = tree.nodes[index].index();
            int second = first + 1;
            float cost = direct + inherited;
            if (cost < bestCost) {
                best = index;
                bestCost = cost;
            }
            inherited += direct - base;
            b3TreeNode left = tree.nodes[first];
            b3TreeNode right = tree.nodes[second];
            float leftDirect = unionArea(left.aabb, box);
            float rightDirect = unionArea(right.aabb, box);
            float leftArea = 0;
            float rightArea = 0;
            float leftLower = Float.MAX_VALUE;
            float rightLower = Float.MAX_VALUE;
            if (left.leaf()) {
                cost = leftDirect + inherited;
                if (cost < bestCost) {
                    best = first;
                    bestCost = cost;
                }
            } else {
                leftArea = area(left.aabb);
                leftLower = inherited + leftDirect + b3MinFloat(area - leftArea, 0);
            }
            if (right.leaf()) {
                cost = rightDirect + inherited;
                if (cost < bestCost) {
                    best = second;
                    bestCost = cost;
                }
            } else {
                rightArea = area(right.aabb);
                rightLower = inherited + rightDirect + b3MinFloat(area - rightArea, 0);
            }
            if ((left.leaf() && right.leaf()) || (bestCost <= leftLower && bestCost <= rightLower)) {
                break;
            }
            if (leftLower == rightLower && !left.leaf()) {
                leftLower = centerDistanceSquared(left.aabb, centerX, centerY, centerZ);
                rightLower = centerDistanceSquared(right.aabb, centerX, centerY, centerZ);
            }
            if (leftLower < rightLower && !left.leaf()) {
                index = first;
                base = leftArea;
                direct = leftDirect;
            } else {
                index = second;
                base = rightArea;
                direct = rightDirect;
            }
        }
        return best;
    }

    private static void rotate(b3DynamicTree tree, int index) {
        int first = tree.nodes[index].index();
        int second = first + 1;
        b3TreeNode left = tree.nodes[first];
        b3TreeNode right = tree.nodes[second];
        int down = -1;
        int up = -1;
        float bestDelta = 0;
        if (!right.leaf()) {
            int f = right.index();
            int g = f + 1;
            float base = area(right.aabb);
            float delta = unionArea(left.aabb, tree.nodes[g].aabb) - base;
            if (delta < bestDelta) {
                down = first;
                up = f;
                bestDelta = delta;
            }
            delta = unionArea(left.aabb, tree.nodes[f].aabb) - base;
            if (delta < bestDelta) {
                down = first;
                up = g;
                bestDelta = delta;
            }
        }
        if (!left.leaf()) {
            int d = left.index();
            int e = d + 1;
            float base = area(left.aabb);
            float delta = unionArea(right.aabb, tree.nodes[e].aabb) - base;
            if (delta < bestDelta) {
                down = second;
                up = d;
                bestDelta = delta;
            }
            delta = unionArea(right.aabb, tree.nodes[d].aabb) - base;
            if (delta < bestDelta) {
                down = second;
                up = e;
            }
        }
        if (down != -1) {
            b3TreeNode swap = tree.nodes[down];
            tree.nodes[down] = tree.nodes[up];
            tree.nodes[up] = swap;
            linkChildren(tree, down);
            linkChildren(tree, up);
            if (!isOrdered(tree, down) || !isOrdered(tree, up)) {
                tree.dfsOrdered = false;
            }
            int sibling = down ^ 1;
            internal(tree, sibling, tree.nodes[sibling].index());
        }
    }

    static int rebuild(b3DynamicTree tree, boolean full) {
        if (tree.proxyCount == 0 || (!full && (tree.nodes[0].flagIndex & MOVED) == 0 && tree.dfsOrdered)) {
            return 0;
        }
        if (tree.swapNodes == null) {
            tree.swapNodes = newNodes(tree.nodes.length);
        }
        if (tree.proxyCount > tree.rebuildCapacity) {
            int capacity = tree.proxyCount + tree.proxyCount / 2;
            tree.leafNodes = newNodes(capacity);
            tree.leafCenters = b3Vec3.array(capacity);
            tree.rebuildCapacity = capacity;
        }
        if (tree.workspace.rebuildStack.length < tree.nodeEnd) {
            tree.workspace.rebuildStack = new int[Math.max(1024, tree.nodeEnd)];
        }
        int[] stack = tree.workspace.rebuildStack;
        int count = 0;
        int leafCount = 0;
        if (tree.nodes[0].leaf() || (!full && (tree.nodes[0].flagIndex & MOVED) == 0)) {
            stageLeaf(tree, 0, tree.nodes[0], full);
            leafCount = 1;
        } else {
            stack[count++] = tree.nodes[0].index();
        }
        while (count > 0) {
            int pair = stack[--count];
            for (int i = 0; i < 2; i++) {
                b3TreeNode node = tree.nodes[pair + i];
                if (!node.leaf() && (full || (node.flagIndex & MOVED) != 0)) {
                    stack[count++] = node.index();
                } else {
                    stageLeaf(tree, leafCount++, node, full);
                }
            }
        }
        b3TreeNode[] oldNodes = tree.nodes;
        tree.nodes = tree.swapNodes;
        tree.swapNodes = oldNodes;
        makeEmpty(tree.nodes[1]);
        tree.nodeEnd = 2;
        tree.pairFreeList = -1;
        tree.parents[0] = -1;
        tree.parents[1] = -1;
        buildSubtree(tree, 0, tree.leafNodes, tree.leafCenters, 0, leafCount, oldNodes);
        tree.dfsOrdered = true;
        return leafCount;
    }

    private static void stageLeaf(b3DynamicTree tree, int index, b3TreeNode node, boolean full) {
        b3TreeNode staged = tree.leafNodes[index];
        staged.copyFrom(node);
        if (!full) {
            staged.flagIndex &= ~MOVED;
        }
        tree.leafCenters[index].set(.5f * (node.aabb.lowerBound.x + node.aabb.upperBound.x),
                .5f * (node.aabb.lowerBound.y + node.aabb.upperBound.y),
                .5f * (node.aabb.lowerBound.z + node.aabb.upperBound.z));
    }

    private static void buildSubtree(b3DynamicTree tree, int index, b3TreeNode[] leaves, b3Vec3[] centers,
            int start, int count, b3TreeNode[] oldNodes) {
        if (count == 1) {
            copySubtree(tree, leaves[start], index, oldNodes);
            return;
        }
        int pair = pair(tree, index);
        int split = partition(leaves, centers, start, count);
        buildSubtree(tree, pair, leaves, centers, start, split, oldNodes);
        buildSubtree(tree, pair + 1, leaves, centers, start + split, count - split, oldNodes);
        internal(tree, index, pair);
    }

    private static void copySubtree(b3DynamicTree tree, b3TreeNode original, int index,
            b3TreeNode[] oldNodes) {
        b3TreeNode node = tree.nodes[index];
        node.copyFrom(original);
        if (node.leaf()) {
            tree.proxies[node.index()].node = index;
            return;
        }
        int oldPair = node.index();
        int newPair = pair(tree, index);
        node.flagIndex = (node.flagIndex & ~INDEX_MASK) | newPair;
        copySubtree(tree, oldNodes[oldPair], newPair, oldNodes);
        copySubtree(tree, oldNodes[oldPair + 1], newPair + 1, oldNodes);
    }

    private static int partition(b3TreeNode[] leaves, b3Vec3[] centers, int start, int count) {
        if (count <= 2) {
            return count / 2;
        }
        b3Vec3 firstCenter = centers[start];
        float lowerX = firstCenter.x;
        float lowerY = firstCenter.y;
        float lowerZ = firstCenter.z;
        float upperX = lowerX;
        float upperY = lowerY;
        float upperZ = lowerZ;
        for (int i = start + 1; i < start + count; i++) {
            b3Vec3 center = centers[i];
            lowerX = b3MinFloat(lowerX, center.x);
            lowerY = b3MinFloat(lowerY, center.y);
            lowerZ = b3MinFloat(lowerZ, center.z);
            upperX = b3MaxFloat(upperX, center.x);
            upperY = b3MaxFloat(upperY, center.y);
            upperZ = b3MaxFloat(upperZ, center.z);
        }
        float dx = upperX - lowerX;
        float dy = upperY - lowerY;
        float dz = upperZ - lowerZ;
        int axis = dx >= dy && dx >= dz ? 0 : dy >= dz ? 1 : 2;
        float pivot = .5f * (axis == 0 ? lowerX + upperX : axis == 1 ? lowerY + upperY : lowerZ + upperZ);
        int first = start;
        int second = start + count;
        while (first < second) {
            while (first < second && coordinate(centers[first], axis) < pivot) {
                first++;
            }
            while (first < second && coordinate(centers[second - 1], axis) >= pivot) {
                second--;
            }
            if (first < second) {
                b3TreeNode node = leaves[first];
                leaves[first] = leaves[second - 1];
                leaves[second - 1] = node;
                b3Vec3 point = centers[first];
                centers[first] = centers[second - 1];
                centers[second - 1] = point;
                first++;
                second--;
            }
        }
        int split = first - start;
        return 0 < split && split < count ? split : count / 2;
    }

    private static float unionArea(b3AABB a, b3AABB b) {
        float x = b3MaxFloat(a.upperBound.x, b.upperBound.x) - b3MinFloat(a.lowerBound.x, b.lowerBound.x);
        float y = b3MaxFloat(a.upperBound.y, b.upperBound.y) - b3MinFloat(a.lowerBound.y, b.lowerBound.y);
        float z = b3MaxFloat(a.upperBound.z, b.upperBound.z) - b3MinFloat(a.lowerBound.z, b.lowerBound.z);
        return 2 * (x * z + y * x + z * y);
    }

    private static float centerDistanceSquared(b3AABB bounds, float x, float y, float z) {
        float dx = .5f * (bounds.lowerBound.x + bounds.upperBound.x) - x;
        float dy = .5f * (bounds.lowerBound.y + bounds.upperBound.y) - y;
        float dz = .5f * (bounds.lowerBound.z + bounds.upperBound.z) - z;
        return dx * dx + dy * dy + dz * dz;
    }

    private static float coordinate(b3Vec3 point, int axis) {
        return axis == 0 ? point.x : axis == 1 ? point.y : point.z;
    }

    private static void enlargeInto(b3AABB a, b3AABB b) {
        if (b.lowerBound.x < a.lowerBound.x) {
            a.lowerBound.x = b.lowerBound.x;
        }
        if (b.lowerBound.y < a.lowerBound.y) {
            a.lowerBound.y = b.lowerBound.y;
        }
        if (b.lowerBound.z < a.lowerBound.z) {
            a.lowerBound.z = b.lowerBound.z;
        }
        if (b.upperBound.x > a.upperBound.x) {
            a.upperBound.x = b.upperBound.x;
        }
        if (b.upperBound.y > a.upperBound.y) {
            a.upperBound.y = b.upperBound.y;
        }
        if (b.upperBound.z > a.upperBound.z) {
            a.upperBound.z = b.upperBound.z;
        }
    }

    private static void unionInto(b3AABB result, b3AABB a, b3AABB b) {
        result.lowerBound.set(b3MinFloat(a.lowerBound.x, b.lowerBound.x),
                b3MinFloat(a.lowerBound.y, b.lowerBound.y),
                b3MinFloat(a.lowerBound.z, b.lowerBound.z));
        result.upperBound.set(b3MaxFloat(a.upperBound.x, b.upperBound.x),
                b3MaxFloat(a.upperBound.y, b.upperBound.y),
                b3MaxFloat(a.upperBound.z, b.upperBound.z));
    }

    private static float area(b3AABB bounds) {
        float x = bounds.upperBound.x - bounds.lowerBound.x;
        float y = bounds.upperBound.y - bounds.lowerBound.y;
        float z = bounds.upperBound.z - bounds.lowerBound.z;
        return 2 * (x * z + y * x + z * y);
    }
}
