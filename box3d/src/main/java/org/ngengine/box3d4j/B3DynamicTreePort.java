package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_DEFAULT_CATEGORY_BITS;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.b3AABB_Center;
import static org.ngengine.box3d4j.B3.b3AABB_Contains;
import static org.ngengine.box3d4j.B3.b3AABB_Extents;
import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Clamp;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3IsValidAABB;
import static org.ngengine.box3d4j.B3.b3Max;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MaxInt;
import static org.ngengine.box3d4j.B3.b3Min;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3_allocatedNode;
import static org.ngengine.box3d4j.B3.b3_enlargedNode;
import static org.ngengine.box3d4j.B3.b3_leafNode;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;

/**
 * Dispatches paired trees and explicitly versioned classic tree files.
 */
final class B3DynamicTreePort {
    private static final long LEGACY_VERSION = 0x93EDAF889FD30B4AL;
    private static final ThreadLocal<int[]> REBUILD_STACK = ThreadLocal.withInitial(() -> new int[1024]);
    private static final ThreadLocal<QueryScratchPool> QUERY_SCRATCH = ThreadLocal
            .withInitial(QueryScratchPool::new);

    private static final class QueryScratch {
        int[] nodes = new int[1024];
        float[] distances = new float[1024];

        void ensureCapacity(int capacity) {
            if (capacity <= nodes.length) {
                return;
            }
            int newCapacity = Math.max(capacity, nodes.length + nodes.length / 2);
            nodes = Arrays.copyOf(nodes, newCapacity);
            distances = Arrays.copyOf(distances, newCapacity);
        }
    }

    /**
     * A small per-thread stack keeps query callbacks re-entrant without per-query stack allocation.
     */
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
            depth += 1;
            return scratch;
        }

        void release() {
            depth -= 1;
        }
    }

    private B3DynamicTreePort() {
    }

    static b3DynamicTree create(int proxyCapacity) {
        return B3PairedTree.create(proxyCapacity);
    }

    static void destroy(b3DynamicTree tree) {
        tree.parents = null;
        tree.proxies = null;
        tree.swapNodes = null;
        tree.leafNodes = null;
        tree.workspace = null;
        tree.nodeEnd = tree.pairFreeList = tree.proxyCapacity = tree.proxyFreeList = 0;
        tree.dfsOrdered = false;
        tree.version = 0;
        tree.nodes = new b3TreeNode[0];
        tree.root = 0;
        tree.nodeCount = 0;
        tree.nodeCapacity = 0;
        tree.proxyCount = 0;
        tree.freeList = 0;
        tree.leafIndices = null;
        tree.leafBoxes = null;
        tree.leafCenters = null;
        tree.binIndices = null;
        tree.rebuildCapacity = 0;
    }

    static int createProxy(b3DynamicTree tree, b3AABB aabb, long categoryBits, long userData) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3PairedTree.createProxy(tree, aabb, categoryBits, userData, false);
        }
        requireValidAABB(aabb);
        int proxyId = allocateNode(tree);
        b3TreeNode node = tree.nodes[proxyId];
        copyAABB(node.aabb, aabb);
        node.userData = userData;
        node.categoryBits = categoryBits;
        node.height = 0;
        node.flags = b3_allocatedNode | b3_leafNode;
        insertLeaf(tree, proxyId, true);
        tree.proxyCount += 1;
        return proxyId;
    }

    static void destroyProxy(b3DynamicTree tree, int proxyId) {
        if (tree.version == B3PairedTree.VERSION) {
            B3PairedTree.destroyProxy(tree, proxyId);
            return;
        }
        requireLeaf(tree, proxyId);
        removeLeaf(tree, proxyId);
        freeNode(tree, proxyId);
        if (tree.proxyCount <= 0) {
            throw new IllegalStateException("dynamic tree proxy count underflow");
        }
        tree.proxyCount -= 1;
    }

    static void moveProxy(b3DynamicTree tree, int proxyId, b3AABB aabb) {
        if (tree.version == B3PairedTree.VERSION) {
            B3PairedTree.moveProxy(tree, proxyId, aabb, false);
            return;
        }
        requireValidAABB(aabb);
        requireLeaf(tree, proxyId);
        removeLeaf(tree, proxyId);
        copyAABB(tree.nodes[proxyId].aabb, aabb);
        insertLeaf(tree, proxyId, false);
    }

    static void enlargeProxy(b3DynamicTree tree, int proxyId, b3AABB aabb) {
        if (tree.version == B3PairedTree.VERSION) {
            B3PairedTree.enlargeProxy(tree, proxyId, aabb);
            return;
        }
        requireValidAABB(aabb);
        requireLeaf(tree, proxyId);
        b3TreeNode node = tree.nodes[proxyId];
        if (b3AABB_Contains(node.aabb, aabb)) {
            throw new IllegalArgumentException("enlarged proxy must grow beyond its current AABB");
        }
        copyAABB(node.aabb, aabb);
        int parentIndex = node.parent;
        while (parentIndex != B3_NULL_INDEX) {
            node = tree.nodes[parentIndex];
            boolean changed = enlargeAABB(node.aabb, aabb);
            node.flags |= b3_enlargedNode;
            parentIndex = node.parent;
            if (!changed) {
                break;
            }
        }
        while (parentIndex != B3_NULL_INDEX) {
            node = tree.nodes[parentIndex];
            if ((node.flags & b3_enlargedNode) != 0) {
                break;
            }
            node.flags |= b3_enlargedNode;
            parentIndex = node.parent;
        }
    }

    static void setCategoryBits(b3DynamicTree tree, int proxyId, long categoryBits) {
        if (tree.version == B3PairedTree.VERSION) {
            currentProxy(tree, proxyId).categoryBits = categoryBits;
            return;
        }
        requireLeaf(tree, proxyId);
        tree.nodes[proxyId].categoryBits = categoryBits;
        int nodeIndex = tree.nodes[proxyId].parent;
        while (nodeIndex != B3_NULL_INDEX) {
            b3TreeNode node = tree.nodes[nodeIndex];
            node.categoryBits = tree.nodes[node.child1].categoryBits | tree.nodes[node.child2].categoryBits;
            nodeIndex = node.parent;
        }
    }

    static long getCategoryBits(b3DynamicTree tree, int proxyId) {
        if (tree.version == B3PairedTree.VERSION) {
            return currentProxy(tree, proxyId).categoryBits;
        }
        requireAllocated(tree, proxyId);
        return tree.nodes[proxyId].categoryBits;
    }

    static int getHeight(b3DynamicTree tree) {
        if (tree.version == B3PairedTree.VERSION) {
            return tree.nodes[0].height();
        }
        return tree.root == B3_NULL_INDEX ? 0 : tree.nodes[tree.root].height;
    }

    static float getAreaRatio(b3DynamicTree tree) {
        if (tree.version == B3PairedTree.VERSION) {
            return currentAreaRatio(tree);
        }
        if (tree.root == B3_NULL_INDEX) {
            return 0.0f;
        }
        float rootArea = perimeter(tree.nodes[tree.root].aabb);
        float totalArea = 0.0f;
        for (int i = 0; i < tree.nodeCapacity; ++i) {
            b3TreeNode node = tree.nodes[i];
            if (!node.isAllocated() || node.isLeaf() || i == tree.root) {
                continue;
            }
            totalArea += perimeter(node.aabb);
        }
        return totalArea / rootArea;
    }

    static b3AABB getRootBounds(b3DynamicTree tree) {
        if (tree.version == B3PairedTree.VERSION) {
            return tree.proxyCount == 0 ? new b3AABB() : tree.nodes[0].aabb.copy();
        }
        return tree.root == B3_NULL_INDEX ? new b3AABB() : tree.nodes[tree.root].aabb.copy();
    }

    static int getByteCount(b3DynamicTree tree) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3PairedTree.byteCount(tree);
        }
        return 80 + 48 * tree.nodeCapacity + 44 * tree.rebuildCapacity;
    }

    static b3TreeStats query(b3DynamicTree tree, b3AABB aabb, long maskBits, boolean requireAllBits,
            b3TreeQueryCallbackFcn callback, Object context) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3PairedTree.query(tree, aabb, maskBits, requireAllBits, callback, context);
        }
        if (callback == null) {
            throw new IllegalArgumentException("tree query callback is required");
        }
        b3TreeStats result = new b3TreeStats();
        if (tree.nodeCount == 0) {
            return result;
        }
        QueryScratchPool pool = QUERY_SCRATCH.get();
        QueryScratch scratch = pool.acquire();
        try {
            int[] stack = scratch.nodes;
            int count = 0;
            stack[count++] = tree.root;
            while (count > 0) {
                int nodeId = stack[--count];
                b3TreeNode node = tree.nodes[nodeId];
                result.nodeVisits += 1;
                boolean bitMatch = requireAllBits
                        ? (node.categoryBits & maskBits) == maskBits
                        : (node.categoryBits & maskBits) != 0;
                if (bitMatch && b3AABB_Overlaps(node.aabb, aabb)) {
                    if (node.isLeaf()) {
                        boolean proceed = callback.invoke(nodeId, node.userData, context);
                        result.leafVisits += 1;
                        if (!proceed) {
                            return result;
                        }
                    } else {
                        scratch.ensureCapacity(count + 2);
                        stack = scratch.nodes;
                        stack[count++] = node.child1;
                        stack[count++] = node.child2;
                    }
                }
            }
            return result;
        } finally {
            pool.release();
        }
    }

    static b3TreeStats queryClosest(b3DynamicTree tree, b3Vec3 point, long maskBits,
            boolean requireAllBits, b3TreeQueryClosestCallbackFcn callback,
            Object context, float[] minDistanceSqr) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3PairedTree.queryClosest(tree, point, maskBits, requireAllBits, callback, context,
                    minDistanceSqr);
        }
        if (callback == null || minDistanceSqr == null || minDistanceSqr.length == 0) {
            throw new IllegalArgumentException("closest query callback and distance output are required");
        }
        b3TreeStats result = new b3TreeStats();
        if (tree.nodeCount == 0) {
            return result;
        }
        float minimum = minDistanceSqr[0];
        QueryScratchPool pool = QUERY_SCRATCH.get();
        QueryScratch scratch = pool.acquire();
        try {
            int[] nodeStack = scratch.nodes;
            float[] distanceStack = scratch.distances;
            int count = 0;
            nodeStack[count] = tree.root;
            distanceStack[count++] = distanceToNodeSquared(point, tree.nodes[tree.root]);
            while (count > 0) {
                count -= 1;
                int nodeIndex = nodeStack[count];
                float nodeDistance = distanceStack[count];
                b3TreeNode node = tree.nodes[nodeIndex];
                result.nodeVisits += 1;
                boolean bitMatch = requireAllBits
                        ? (node.categoryBits & maskBits) == maskBits
                        : (node.categoryBits & maskBits) != 0;
                if (bitMatch && nodeDistance < minimum) {
                    if (node.isLeaf()) {
                        float distance = callback.invoke(minimum, nodeIndex, node.userData, context);
                        if (distance < minimum) {
                            minimum = distance;
                        }
                        result.leafVisits += 1;
                    } else {
                        int child1 = node.child1;
                        int child2 = node.child2;
                        float distance1 = distanceToNodeSquared(point, tree.nodes[child1]);
                        float distance2 = distanceToNodeSquared(point, tree.nodes[child2]);
                        scratch.ensureCapacity(count + 2);
                        nodeStack = scratch.nodes;
                        distanceStack = scratch.distances;
                        if (distance2 < distance1) {
                            nodeStack[count] = child1;
                            distanceStack[count++] = distance1;
                            nodeStack[count] = child2;
                            distanceStack[count++] = distance2;
                        } else {
                            nodeStack[count] = child2;
                            distanceStack[count++] = distance2;
                            nodeStack[count] = child1;
                            distanceStack[count++] = distance1;
                        }
                    }
                }
            }
            minDistanceSqr[0] = minimum;
            return result;
        } finally {
            pool.release();
        }
    }

    static b3TreeStats rayCast(b3DynamicTree tree, b3RayCastInput input, long maskBits,
            boolean requireAllBits, b3TreeRayCastCallbackFcn callback, Object context) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3PairedTree.rayCast(tree, input, maskBits, requireAllBits, callback, context);
        }
        if (input == null || callback == null) {
            throw new IllegalArgumentException("tree ray cast input is required");
        }
        b3TreeStats result = new b3TreeStats();
        if (tree.nodeCount == 0) {
            return result;
        }
        b3Vec3 p1 = input.origin;
        b3Vec3 delta = input.translation;
        float maxFraction = input.maxFraction;
        b3Vec3 p2 = b3MulAdd(p1, maxFraction, delta);
        b3AABB segment = new b3AABB(b3Min(p1, p2), b3Max(p1, p2));
        int[] stack = REBUILD_STACK.get();
        int count = 0;
        stack[count++] = tree.root;
        b3RayCastInput subInput = new b3RayCastInput(input.origin, input.translation, input.maxFraction);
        while (count > 0) {
            int nodeId = stack[--count];
            b3TreeNode node = tree.nodes[nodeId];
            result.nodeVisits += 1;
            boolean bitMatch = requireAllBits
                    ? (node.categoryBits & maskBits) == maskBits
                    : (node.categoryBits & maskBits) != 0;
            if (!bitMatch || !b3AABB_Overlaps(node.aabb, segment)
                    || !B3MeshPort.testBoundsRayOverlap(node.aabb.lowerBound, node.aabb.upperBound, p1,
                            delta)) {
                continue;
            }
            if (node.isLeaf()) {
                subInput.maxFraction = maxFraction;
                float value = callback.invoke(subInput, nodeId, node.userData, context);
                result.leafVisits += 1;
                if (value == 0.0f) {
                    return result;
                }
                if (0.0f < value && value <= maxFraction) {
                    maxFraction = value;
                    p2 = b3MulAdd(p1, maxFraction, delta);
                    segment.lowerBound = b3Min(p1, p2);
                    segment.upperBound = b3Max(p1, p2);
                }
            } else {
                b3Vec3 center1 = b3AABB_Center(tree.nodes[node.child1].aabb);
                b3Vec3 center2 = b3AABB_Center(tree.nodes[node.child2].aabb);
                if (b3DistanceSquared(center1, p1) < b3DistanceSquared(center2, p1)) {
                    stack[count++] = node.child2;
                    stack[count++] = node.child1;
                } else {
                    stack[count++] = node.child1;
                    stack[count++] = node.child2;
                }
            }
        }
        return result;
    }

    static b3TreeStats boxCast(b3DynamicTree tree, b3BoxCastInput input, long maskBits,
            boolean requireAllBits, b3TreeBoxCastCallbackFcn callback, Object context) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3PairedTree.boxCast(tree, input, maskBits, requireAllBits, callback, context);
        }
        if (input == null || input.box == null || callback == null) {
            throw new IllegalArgumentException("tree box cast input is required");
        }
        b3TreeStats result = new b3TreeStats();
        if (tree.nodeCount == 0) {
            return result;
        }
        b3AABB originBox = input.box;
        b3Vec3 p1 = b3AABB_Center(originBox);
        b3Vec3 extension = b3AABB_Extents(originBox);
        b3Vec3 delta = input.translation;
        float maxFraction = input.maxFraction;
        b3Vec3 translation = b3MulSV(maxFraction, delta);
        b3AABB total = new b3AABB(
                b3Min(originBox.lowerBound, b3Add(originBox.lowerBound, translation)),
                b3Max(originBox.upperBound, b3Add(originBox.upperBound, translation)));
        b3BoxCastInput subInput = new b3BoxCastInput(input.box, input.translation, input.maxFraction);
        int[] stack = new int[1024];
        int count = 0;
        stack[count++] = tree.root;
        while (count > 0) {
            int nodeId = stack[--count];
            b3TreeNode node = tree.nodes[nodeId];
            result.nodeVisits += 1;
            boolean bitMatch = requireAllBits
                    ? (node.categoryBits & maskBits) == maskBits
                    : (node.categoryBits & maskBits) != 0;
            if (!bitMatch || !b3AABB_Overlaps(node.aabb, total)) {
                continue;
            }
            b3Vec3 lower = b3Sub(node.aabb.lowerBound, extension);
            b3Vec3 upper = b3Add(node.aabb.upperBound, extension);
            if (!B3MeshPort.testBoundsRayOverlap(lower, upper, p1, delta)) {
                continue;
            }
            if (node.isLeaf()) {
                subInput.maxFraction = maxFraction;
                float value = callback.invoke(subInput, nodeId, node.userData, context);
                result.leafVisits += 1;
                if (value == 0.0f) {
                    return result;
                }
                if (0.0f < value && value < maxFraction) {
                    maxFraction = value;
                    translation = b3MulSV(maxFraction, delta);
                    total.lowerBound = b3Min(originBox.lowerBound, b3Add(originBox.lowerBound, translation));
                    total.upperBound = b3Max(originBox.upperBound, b3Add(originBox.upperBound, translation));
                }
            } else {
                b3Vec3 center1 = b3AABB_Center(tree.nodes[node.child1].aabb);
                b3Vec3 center2 = b3AABB_Center(tree.nodes[node.child2].aabb);
                if (b3DistanceSquared(center1, p1) < b3DistanceSquared(center2, p1)) {
                    stack[count++] = node.child2;
                    stack[count++] = node.child1;
                } else {
                    stack[count++] = node.child1;
                    stack[count++] = node.child2;
                }
            }
        }
        return result;
    }

    static int rebuild(b3DynamicTree tree, boolean fullBuild) {
        if (tree.version == B3PairedTree.VERSION) {
            return B3PairedTree.rebuild(tree, fullBuild);
        }
        int proxyCount = tree.proxyCount;
        if (proxyCount == 0) {
            return 0;
        }
        if (proxyCount > tree.rebuildCapacity) {
            int capacity = proxyCount + proxyCount / 2;
            tree.leafIndices = new int[capacity];
            tree.leafCenters = new b3Vec3[capacity];
            tree.leafBoxes = null;
            tree.binIndices = null;
            tree.rebuildCapacity = capacity;
        }
        int leafCount = 0;
        int[] stack = new int[1024];
        int stackCount = 0;
        int nodeIndex = tree.root;
        while (true) {
            b3TreeNode node = tree.nodes[nodeIndex];
            if (node.isLeaf() || ((node.flags & b3_enlargedNode) == 0 && !fullBuild)) {
                tree.leafIndices[leafCount] = nodeIndex;
                b3Vec3 center = tree.leafCenters[leafCount];
                if (center == null) {
                    center = new b3Vec3();
                    tree.leafCenters[leafCount] = center;
                }
                center.set(0.5f * (node.aabb.lowerBound.x + node.aabb.upperBound.x),
                        0.5f * (node.aabb.lowerBound.y + node.aabb.upperBound.y),
                        0.5f * (node.aabb.lowerBound.z + node.aabb.upperBound.z));
                leafCount += 1;
                node.parent = B3_NULL_INDEX;
            } else {
                int doomed = nodeIndex;
                nodeIndex = node.child1;
                stack[stackCount++] = node.child2;
                freeNode(tree, doomed);
                continue;
            }
            if (stackCount == 0) {
                break;
            }
            nodeIndex = stack[--stackCount];
        }
        tree.root = buildTree(tree, 0, leafCount, B3_NULL_INDEX);
        validate(tree, false);
        return leafCount;
    }

    static void save(b3DynamicTree tree, String fileName) {
        if (tree == null || fileName == null) {
            return;
        }
        if (tree.version == B3PairedTree.VERSION) {
            try {
                Files.write(Path.of(fileName), B3PairedTree.save(tree));
            } catch (IOException error) {
                throw new IllegalArgumentException("could not save dynamic tree", error);
            }
            return;
        }
        if (tree == null || fileName == null) {
            return;
        }
        int byteCount;
        try {
            byteCount = Math.addExact(80, Math.multiplyExact(48, tree.nodeCapacity));
        } catch (ArithmeticException ignored) {
            return;
        }
        ByteBuffer bytes = ByteBuffer.allocate(byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, tree.version);
        bytes.putLong(8, 0L);
        bytes.putInt(16, tree.root);
        bytes.putInt(20, tree.nodeCount);
        bytes.putInt(24, tree.nodeCapacity);
        bytes.putInt(28, tree.proxyCount);
        bytes.putInt(32, tree.freeList);
        bytes.putLong(40, 0L);
        bytes.putLong(48, 0L);
        bytes.putLong(56, 0L);
        bytes.putLong(64, 0L);
        bytes.putInt(72, 0);
        for (int i = 0; i < tree.nodeCapacity; ++i) {
            b3TreeNode node = tree.nodes[i];
            int offset = 80 + 48 * i;
            putVec(bytes, offset, node.aabb.lowerBound);
            putVec(bytes, offset + 12, node.aabb.upperBound);
            bytes.putLong(offset + 24, node.categoryBits);
            long union = node.isAllocated()
                    ? (node.isLeaf() ? node.userData : packChildren(node.child1, node.child2))
                    : node.unionData;
            bytes.putLong(offset + 32, union);
            bytes.putInt(offset + 40, node.isAllocated() ? node.parent : node.next);
            bytes.putShort(offset + 44, (short) node.height);
            bytes.putShort(offset + 46, (short) node.flags);
        }
        try {
            Files.write(Path.of(fileName), bytes.array());
        } catch (IOException ignored) {
            // Native Box3D silently returns when the debug file cannot be opened.
        }
    }

    static b3DynamicTree load(String fileName, float scale) {
        if (fileName == null) {
            return new b3DynamicTree();
        }
        try {
            byte[] raw = Files.readAllBytes(Path.of(fileName));
            if (raw.length >= 8 && ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN)
                    .getLong(0) == B3PairedTree.VERSION) {
                return B3PairedTree.load(raw, scale);
            }
            if (raw.length < 80) {
                return new b3DynamicTree();
            }
            ByteBuffer bytes = ByteBuffer.wrap(raw).order(ByteOrder.LITTLE_ENDIAN);
            if (bytes.getLong(0) != LEGACY_VERSION) {
                return new b3DynamicTree();
            }
            int capacity = bytes.getInt(24);
            if (capacity < 0 || raw.length < 80L + 48L * capacity) {
                return new b3DynamicTree();
            }
            b3DynamicTree tree = new b3DynamicTree();
            tree.version = bytes.getLong(0);
            tree.root = bytes.getInt(16);
            tree.nodeCount = bytes.getInt(20);
            tree.nodeCapacity = capacity;
            tree.proxyCount = bytes.getInt(28);
            tree.freeList = bytes.getInt(32);
            tree.nodes = new b3TreeNode[capacity];
            for (int i = 0; i < capacity; ++i) {
                int offset = 80 + 48 * i;
                b3TreeNode node = new b3TreeNode();
                node.aabb = new b3AABB(
                        b3MulSV(scale, getVec(bytes, offset)),
                        b3MulSV(scale, getVec(bytes, offset + 12)));
                node.categoryBits = bytes.getLong(offset + 24);
                node.unionData = bytes.getLong(offset + 32);
                int parentOrNext = bytes.getInt(offset + 40);
                node.height = Short.toUnsignedInt(bytes.getShort(offset + 44));
                node.flags = Short.toUnsignedInt(bytes.getShort(offset + 46));
                if (node.isAllocated()) {
                    node.parent = parentOrNext;
                    if (node.isLeaf()) {
                        node.userData = node.unionData;
                    } else {
                        node.setChildren((int) node.unionData, (int) (node.unionData >>> 32));
                    }
                } else {
                    node.next = parentOrNext;
                }
                tree.nodes[i] = node;
            }
            return tree;
        } catch (IOException | RuntimeException ignored) {
            return new b3DynamicTree();
        }
    }

    static b3TreeProxy currentProxy(b3DynamicTree tree, int proxyId) {
        if (tree.proxies == null || proxyId < 0 || proxyId >= tree.proxyCapacity
                || tree.proxies[proxyId].node == B3_NULL_INDEX) {
            throw new IllegalArgumentException("invalid dynamic-tree proxy");
        }
        return tree.proxies[proxyId];
    }

    private static float currentAreaRatio(b3DynamicTree tree) {
        if (tree.proxyCount == 0) {
            return 0;
        }
        float rootArea = perimeter(tree.nodes[0].aabb);
        if (rootArea <= 0) {
            return 0;
        }
        float totalArea = 0;
        for (int i = 2; i < tree.nodeEnd; i++) {
            if (!tree.nodes[i].leaf()) {
                totalArea += perimeter(tree.nodes[i].aabb);
            }
        }
        return totalArea / rootArea;
    }

    private static long packChildren(int child1, int child2) {
        return Integer.toUnsignedLong(child1) | Integer.toUnsignedLong(child2) << 32;
    }

    private static void putVec(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }

    private static b3Vec3 getVec(ByteBuffer bytes, int offset) {
        return new b3Vec3(bytes.getFloat(offset), bytes.getFloat(offset + 4), bytes.getFloat(offset + 8));
    }

    private static int buildTree(b3DynamicTree tree, int start, int count, int parent) {
        if (count == 1) {
            int leaf = tree.leafIndices[start];
            tree.nodes[leaf].parent = parent;
            return leaf;
        }
        int root = allocateNode(tree);
        tree.nodes[root].parent = parent;
        int split = partitionMid(tree.leafIndices, tree.leafCenters, start, count);
        int child1 = buildTree(tree, start, split, root);
        int child2 = buildTree(tree, start + split, count - split, root);
        b3TreeNode node = tree.nodes[root];
        node.setChildren(child1, child2);
        setUnion(node.aabb, tree.nodes[child1].aabb, tree.nodes[child2].aabb);
        node.height = 1 + b3MaxInt(tree.nodes[child1].height, tree.nodes[child2].height);
        node.categoryBits = tree.nodes[child1].categoryBits | tree.nodes[child2].categoryBits;
        return root;
    }

    private static int partitionMid(int[] indices, b3Vec3[] centers, int start, int count) {
        if (count <= 2) {
            return count / 2;
        }
        b3Vec3 first = centers[start];
        float lowerX = first.x;
        float lowerY = first.y;
        float lowerZ = first.z;
        float upperX = first.x;
        float upperY = first.y;
        float upperZ = first.z;
        for (int i = 1; i < count; ++i) {
            b3Vec3 point = centers[start + i];
            lowerX = b3MinFloat(lowerX, point.x);
            lowerY = b3MinFloat(lowerY, point.y);
            lowerZ = b3MinFloat(lowerZ, point.z);
            upperX = b3MaxFloat(upperX, point.x);
            upperY = b3MaxFloat(upperY, point.y);
            upperZ = b3MaxFloat(upperZ, point.z);
        }
        float sizeX = upperX - lowerX;
        float sizeY = upperY - lowerY;
        float sizeZ = upperZ - lowerZ;
        int axis = sizeX >= sizeY && sizeX >= sizeZ ? 0 : (sizeY >= sizeZ ? 1 : 2);
        float pivot = axis == 0 ? 0.5f * (lowerX + upperX)
                : axis == 1 ? 0.5f * (lowerY + upperY) : 0.5f * (lowerZ + upperZ);
        int i1 = 0;
        int i2 = count;
        while (i1 < i2) {
            while (i1 < i2 && component(centers[start + i1], axis) < pivot) {
                i1 += 1;
            }
            while (i1 < i2 && component(centers[start + i2 - 1], axis) >= pivot) {
                i2 -= 1;
            }
            if (i1 < i2) {
                int index = indices[start + i1];
                indices[start + i1] = indices[start + i2 - 1];
                indices[start + i2 - 1] = index;
                b3Vec3 point = centers[start + i1];
                centers[start + i1] = centers[start + i2 - 1];
                centers[start + i2 - 1] = point;
                i1 += 1;
                i2 -= 1;
            }
        }
        return i1 > 0 && i1 < count ? i1 : count / 2;
    }

    private static float component(b3Vec3 point, int axis) {
        return axis == 0 ? point.x : (axis == 1 ? point.y : point.z);
    }

    private static float distanceToNodeSquared(b3Vec3 point, b3TreeNode node) {
        b3Vec3 difference = b3Sub(point, b3Clamp(point, node.aabb.lowerBound, node.aabb.upperBound));
        return b3Dot(difference, difference);
    }

    static void validate(b3DynamicTree tree, boolean requireNoEnlarged) {
        if (tree.version == B3PairedTree.VERSION) {
            B3PairedTree.validate(tree);
            if (requireNoEnlarged) {
                for (int i = 0; i < tree.nodeEnd; i++) {
                    if ((tree.nodes[i].flagIndex & B3PairedTree.MOVED) != 0) {
                        throw new IllegalStateException("dynamic tree contains moved nodes");
                    }
                }
            }
            return;
        }
        if (tree.version != LEGACY_VERSION) {
            throw new IllegalStateException("invalid dynamic tree version");
        }
        int allocated = 0;
        for (int i = 0; i < tree.nodeCapacity; ++i) {
            b3TreeNode node = tree.nodes[i];
            if (!node.isAllocated()) {
                continue;
            }
            allocated += 1;
            if (requireNoEnlarged && (node.flags & b3_enlargedNode) != 0) {
                throw new IllegalStateException("dynamic tree contains enlarged nodes");
            }
        }
        if (allocated != tree.nodeCount) {
            throw new IllegalStateException("dynamic tree node count mismatch");
        }
        int freeCount = 0;
        int freeIndex = tree.freeList;
        while (freeIndex != B3_NULL_INDEX) {
            if (freeIndex < 0 || freeIndex >= tree.nodeCapacity || freeCount >= tree.nodeCapacity) {
                throw new IllegalStateException("invalid dynamic tree free list");
            }
            freeIndex = tree.nodes[freeIndex].next;
            freeCount += 1;
        }
        if (tree.nodeCount + freeCount != tree.nodeCapacity) {
            throw new IllegalStateException("dynamic tree pool accounting mismatch");
        }
        if (tree.root == B3_NULL_INDEX) {
            if (tree.nodeCount != 0 || tree.proxyCount != 0) {
                throw new IllegalStateException("empty dynamic tree has live nodes");
            }
            return;
        }
        if (tree.nodes[tree.root].parent != B3_NULL_INDEX) {
            throw new IllegalStateException("dynamic tree root has a parent");
        }
        int computedHeight = validateNode(tree, tree.root);
        if (computedHeight != getHeight(tree)) {
            throw new IllegalStateException("dynamic tree height mismatch");
        }
    }

    private static int validateNode(b3DynamicTree tree, int index) {
        b3TreeNode node = tree.nodes[index];
        requireValidAABB(node.aabb);
        if (node.isLeaf()) {
            if (node.height != 0) {
                throw new IllegalStateException("dynamic tree leaf has non-zero height");
            }
            return 0;
        }
        if (node.child1 < 0 || node.child1 >= tree.nodeCapacity
                || node.child2 < 0 || node.child2 >= tree.nodeCapacity
                || tree.nodes[node.child1].parent != index || tree.nodes[node.child2].parent != index) {
            throw new IllegalStateException("invalid dynamic tree child linkage");
        }
        int height1 = validateNode(tree, node.child1);
        int height2 = validateNode(tree, node.child2);
        int expectedHeight = 1 + b3MaxInt(height1, height2);
        long expectedCategories = tree.nodes[node.child1].categoryBits | tree.nodes[node.child2].categoryBits;
        boolean containsChild1 = b3AABB_Contains(node.aabb, tree.nodes[node.child1].aabb);
        boolean containsChild2 = b3AABB_Contains(node.aabb, tree.nodes[node.child2].aabb);
        if (node.height != expectedHeight || node.categoryBits != expectedCategories
                || !containsChild1 || !containsChild2) {
            throw new IllegalStateException("invalid dynamic tree metrics at node " + index
                    + " (height=" + node.height + "/" + expectedHeight
                    + ", categories=" + Long.toUnsignedString(node.categoryBits) + "/"
                    + Long.toUnsignedString(expectedCategories) + ", contains="
                    + containsChild1 + "/" + containsChild2 + ")");
        }
        if (((tree.nodes[node.child1].flags | tree.nodes[node.child2].flags) & b3_enlargedNode) != 0
                && (node.flags & b3_enlargedNode) == 0) {
            throw new IllegalStateException("dynamic tree enlarged flag did not propagate");
        }
        return expectedHeight;
    }

    private static int allocateNode(b3DynamicTree tree) {
        if (tree.freeList == B3_NULL_INDEX) {
            if (tree.nodeCount != tree.nodeCapacity) {
                throw new IllegalStateException("dynamic tree free list exhausted early");
            }
            int oldCapacity = tree.nodeCapacity;
            tree.nodeCapacity += oldCapacity >> 1;
            tree.nodes = Arrays.copyOf(tree.nodes, tree.nodeCapacity);
            for (int i = oldCapacity; i < tree.nodeCapacity; ++i) {
                tree.nodes[i] = new b3TreeNode();
                tree.nodes[i].next = i + 1;
            }
            tree.nodes[tree.nodeCapacity - 1].next = B3_NULL_INDEX;
            tree.freeList = tree.nodeCount;
        }
        int nodeIndex = tree.freeList;
        b3TreeNode node = tree.nodes[nodeIndex];
        tree.freeList = node.next;
        resetAllocated(node);
        tree.nodeCount += 1;
        return nodeIndex;
    }

    private static void freeNode(b3DynamicTree tree, int nodeId) {
        b3TreeNode node = tree.nodes[nodeId];
        node.unionData = node.isLeaf() ? node.userData : packChildren(node.child1, node.child2);
        node.next = tree.freeList;
        node.flags = 0;
        tree.freeList = nodeId;
        tree.nodeCount -= 1;
    }

    private static void resetAllocated(b3TreeNode node) {
        node.aabb.lowerBound.set(0.0f, 0.0f, 0.0f);
        node.aabb.upperBound.set(0.0f, 0.0f, 0.0f);
        node.categoryBits = B3_DEFAULT_CATEGORY_BITS;
        node.setChildren(B3_NULL_INDEX, B3_NULL_INDEX);
        node.userData = -1L;
        node.unionData = -1L;
        node.parent = B3_NULL_INDEX;
        node.next = B3_NULL_INDEX;
        node.height = 0;
        node.flags = b3_allocatedNode;
    }

    private static int findBestSibling(b3DynamicTree tree, b3AABB boxD) {
        float centerDX = 0.5f * (boxD.upperBound.x + boxD.lowerBound.x);
        float centerDY = 0.5f * (boxD.upperBound.y + boxD.lowerBound.y);
        float centerDZ = 0.5f * (boxD.upperBound.z + boxD.lowerBound.z);
        float areaD = perimeter(boxD);
        b3TreeNode[] nodes = tree.nodes;
        int rootIndex = tree.root;
        b3AABB rootBox = nodes[rootIndex].aabb;
        float areaBase = perimeter(rootBox);
        float directCost = perimeterUnion(rootBox, boxD);
        float inheritedCost = 0.0f;
        int bestSibling = rootIndex;
        float bestCost = directCost;
        int index = rootIndex;
        while (!nodes[index].isLeaf()) {
            int child1 = nodes[index].child1;
            int child2 = nodes[index].child2;
            float cost = directCost + inheritedCost;
            if (cost < bestCost) {
                bestSibling = index;
                bestCost = cost;
            }
            inheritedCost += directCost - areaBase;
            boolean leaf1 = nodes[child1].isLeaf();
            boolean leaf2 = nodes[child2].isLeaf();
            float lowerCost1 = Float.MAX_VALUE;
            b3AABB box1 = nodes[child1].aabb;
            float directCost1 = perimeterUnion(box1, boxD);
            float area1 = 0.0f;
            if (leaf1) {
                float cost1 = directCost1 + inheritedCost;
                if (cost1 < bestCost) {
                    bestSibling = child1;
                    bestCost = cost1;
                }
            } else {
                area1 = perimeter(box1);
                lowerCost1 = inheritedCost + directCost1 + b3MinFloat(areaD - area1, 0.0f);
            }
            float lowerCost2 = Float.MAX_VALUE;
            b3AABB box2 = nodes[child2].aabb;
            float directCost2 = perimeterUnion(box2, boxD);
            float area2 = 0.0f;
            if (leaf2) {
                float cost2 = directCost2 + inheritedCost;
                if (cost2 < bestCost) {
                    bestSibling = child2;
                    bestCost = cost2;
                }
            } else {
                area2 = perimeter(box2);
                lowerCost2 = inheritedCost + directCost2 + b3MinFloat(areaD - area2, 0.0f);
            }
            if (leaf1 && leaf2) {
                break;
            }
            if (bestCost <= lowerCost1 && bestCost <= lowerCost2) {
                break;
            }
            if (lowerCost1 == lowerCost2 && !leaf1) {
                lowerCost1 = centerDistanceSquared(box1, centerDX, centerDY, centerDZ);
                lowerCost2 = centerDistanceSquared(box2, centerDX, centerDY, centerDZ);
            }
            if (lowerCost1 < lowerCost2 && !leaf1) {
                index = child1;
                areaBase = area1;
                directCost = directCost1;
            } else {
                index = child2;
                areaBase = area2;
                directCost = directCost2;
            }
        }
        return bestSibling;
    }

    private static void rotateNodes(b3DynamicTree tree, int iA) {
        b3TreeNode[] n = tree.nodes;
        b3TreeNode a = n[iA];
        if (a.isLeaf()) {
            return;
        }
        int iB = a.child1;
        int iC = a.child2;
        b3TreeNode b = n[iB];
        b3TreeNode c = n[iC];
        boolean leafB = b.isLeaf();
        boolean leafC = c.isLeaf();
        if (leafB && !leafC) {
            int iF = c.child1;
            int iG = c.child2;
            b3TreeNode f = n[iF];
            b3TreeNode g = n[iG];
            float base = perimeter(c.aabb);
            float costBF = perimeterUnion(b.aabb, g.aabb);
            float costBG = perimeterUnion(b.aabb, f.aabb);
            if (base < costBF && base < costBG) {
                return;
            }
            if (costBF < costBG) {
                a.setChild1(iF);
                c.setChild1(iB);
                b.parent = iC;
                f.parent = iA;
                setUnion(c.aabb, b.aabb, g.aabb);
                c.height = 1 + b3MaxInt(b.height, g.height);
                a.height = 1 + b3MaxInt(c.height, f.height);
                c.categoryBits = b.categoryBits | g.categoryBits;
                a.categoryBits = c.categoryBits | f.categoryBits;
                c.flags |= (b.flags | g.flags) & b3_enlargedNode;
                a.flags |= (c.flags | f.flags) & b3_enlargedNode;
            } else {
                a.setChild1(iG);
                c.setChild2(iB);
                b.parent = iC;
                g.parent = iA;
                setUnion(c.aabb, b.aabb, f.aabb);
                c.height = 1 + b3MaxInt(b.height, f.height);
                a.height = 1 + b3MaxInt(c.height, g.height);
                c.categoryBits = b.categoryBits | f.categoryBits;
                a.categoryBits = c.categoryBits | g.categoryBits;
                c.flags |= (b.flags | f.flags) & b3_enlargedNode;
                a.flags |= (c.flags | g.flags) & b3_enlargedNode;
            }
        } else if (leafC && !leafB) {
            int iD = b.child1;
            int iE = b.child2;
            b3TreeNode d = n[iD];
            b3TreeNode e = n[iE];
            float base = perimeter(b.aabb);
            float costCD = perimeterUnion(c.aabb, e.aabb);
            float costCE = perimeterUnion(c.aabb, d.aabb);
            if (base < costCD && base < costCE) {
                return;
            }
            if (costCD < costCE) {
                a.setChild2(iD);
                b.setChild1(iC);
                c.parent = iB;
                d.parent = iA;
                setUnion(b.aabb, c.aabb, e.aabb);
                b.height = 1 + b3MaxInt(c.height, e.height);
                a.height = 1 + b3MaxInt(b.height, d.height);
                b.categoryBits = c.categoryBits | e.categoryBits;
                a.categoryBits = b.categoryBits | d.categoryBits;
                b.flags |= (c.flags | e.flags) & b3_enlargedNode;
                a.flags |= (b.flags | d.flags) & b3_enlargedNode;
            } else {
                a.setChild2(iE);
                b.setChild2(iC);
                c.parent = iB;
                e.parent = iA;
                setUnion(b.aabb, c.aabb, d.aabb);
                b.height = 1 + b3MaxInt(c.height, d.height);
                a.height = 1 + b3MaxInt(b.height, e.height);
                b.categoryBits = c.categoryBits | d.categoryBits;
                a.categoryBits = b.categoryBits | e.categoryBits;
                b.flags |= (c.flags | d.flags) & b3_enlargedNode;
                a.flags |= (b.flags | e.flags) & b3_enlargedNode;
            }
        } else if (!leafB && !leafC) {
            int iD = b.child1;
            int iE = b.child2;
            int iF = c.child1;
            int iG = c.child2;
            b3TreeNode d = n[iD];
            b3TreeNode e = n[iE];
            b3TreeNode f = n[iF];
            b3TreeNode g = n[iG];
            float areaB = perimeter(b.aabb);
            float areaC = perimeter(c.aabb);
            int rotation = 0;
            float best = areaB + areaC;
            float cost = areaB + perimeterUnion(b.aabb, g.aabb);
            if (cost < best) {
                rotation = 1;
                best = cost;
            }
            cost = areaB + perimeterUnion(b.aabb, f.aabb);
            if (cost < best) {
                rotation = 2;
                best = cost;
            }
            cost = areaC + perimeterUnion(c.aabb, e.aabb);
            if (cost < best) {
                rotation = 3;
                best = cost;
            }
            cost = areaC + perimeterUnion(c.aabb, d.aabb);
            if (cost < best) {
                rotation = 4;
            }
            if (rotation == 1) {
                a.setChild1(iF);
                c.setChild1(iB);
                b.parent = iC;
                f.parent = iA;
                setUnion(c.aabb, b.aabb, g.aabb);
                c.height = 1 + b3MaxInt(b.height, g.height);
                a.height = 1 + b3MaxInt(c.height, f.height);
                c.categoryBits = b.categoryBits | g.categoryBits;
                a.categoryBits = c.categoryBits | f.categoryBits;
                c.flags |= (b.flags | g.flags) & b3_enlargedNode;
                a.flags |= (c.flags | f.flags) & b3_enlargedNode;
            } else if (rotation == 2) {
                a.setChild1(iG);
                c.setChild2(iB);
                b.parent = iC;
                g.parent = iA;
                setUnion(c.aabb, b.aabb, f.aabb);
                c.height = 1 + b3MaxInt(b.height, f.height);
                a.height = 1 + b3MaxInt(c.height, g.height);
                c.categoryBits = b.categoryBits | f.categoryBits;
                a.categoryBits = c.categoryBits | g.categoryBits;
                c.flags |= (b.flags | f.flags) & b3_enlargedNode;
                a.flags |= (c.flags | g.flags) & b3_enlargedNode;
            } else if (rotation == 3) {
                a.setChild2(iD);
                b.setChild1(iC);
                c.parent = iB;
                d.parent = iA;
                setUnion(b.aabb, c.aabb, e.aabb);
                b.height = 1 + b3MaxInt(c.height, e.height);
                a.height = 1 + b3MaxInt(b.height, d.height);
                b.categoryBits = c.categoryBits | e.categoryBits;
                a.categoryBits = b.categoryBits | d.categoryBits;
                b.flags |= (c.flags | e.flags) & b3_enlargedNode;
                a.flags |= (b.flags | d.flags) & b3_enlargedNode;
            } else if (rotation == 4) {
                a.setChild2(iE);
                b.setChild2(iC);
                c.parent = iB;
                e.parent = iA;
                setUnion(b.aabb, c.aabb, d.aabb);
                b.height = 1 + b3MaxInt(c.height, d.height);
                a.height = 1 + b3MaxInt(b.height, e.height);
                b.categoryBits = c.categoryBits | d.categoryBits;
                a.categoryBits = b.categoryBits | e.categoryBits;
                b.flags |= (c.flags | d.flags) & b3_enlargedNode;
                a.flags |= (b.flags | e.flags) & b3_enlargedNode;
            }
        }
    }

    private static void insertLeaf(b3DynamicTree tree, int leaf, boolean shouldRotate) {
        if (tree.root == B3_NULL_INDEX) {
            tree.root = leaf;
            tree.nodes[leaf].parent = B3_NULL_INDEX;
            return;
        }
        b3AABB leafAABB = tree.nodes[leaf].aabb;
        int sibling = findBestSibling(tree, leafAABB);
        int oldParent = tree.nodes[sibling].parent;
        int newParent = allocateNode(tree);
        b3TreeNode[] nodes = tree.nodes;
        nodes[newParent].parent = oldParent;
        nodes[newParent].userData = -1L;
        setUnion(nodes[newParent].aabb, leafAABB, nodes[sibling].aabb);
        nodes[newParent].categoryBits = nodes[leaf].categoryBits | nodes[sibling].categoryBits;
        nodes[newParent].height = nodes[sibling].height + 1;
        if (oldParent != B3_NULL_INDEX) {
            if (nodes[oldParent].child1 == sibling) {
                nodes[oldParent].setChild1(newParent);
            } else {
                nodes[oldParent].setChild2(newParent);
            }
        } else {
            tree.root = newParent;
        }
        nodes[newParent].setChildren(sibling, leaf);
        nodes[sibling].parent = newParent;
        nodes[leaf].parent = newParent;
        int index = nodes[leaf].parent;
        while (index != B3_NULL_INDEX) {
            int child1 = nodes[index].child1;
            int child2 = nodes[index].child2;
            setUnion(nodes[index].aabb, nodes[child1].aabb, nodes[child2].aabb);
            nodes[index].categoryBits = nodes[child1].categoryBits | nodes[child2].categoryBits;
            nodes[index].height = 1 + b3MaxInt(nodes[child1].height, nodes[child2].height);
            nodes[index].flags |= (nodes[child1].flags | nodes[child2].flags) & b3_enlargedNode;
            if (shouldRotate) {
                rotateNodes(tree, index);
            }
            index = nodes[index].parent;
        }
    }

    private static void removeLeaf(b3DynamicTree tree, int leaf) {
        if (leaf == tree.root) {
            tree.root = B3_NULL_INDEX;
            return;
        }
        b3TreeNode[] nodes = tree.nodes;
        int parent = nodes[leaf].parent;
        int grandParent = nodes[parent].parent;
        int sibling = nodes[parent].child1 == leaf ? nodes[parent].child2 : nodes[parent].child1;
        if (grandParent != B3_NULL_INDEX) {
            if (nodes[grandParent].child1 == parent) {
                nodes[grandParent].setChild1(sibling);
            } else {
                nodes[grandParent].setChild2(sibling);
            }
            nodes[sibling].parent = grandParent;
            freeNode(tree, parent);
            int index = grandParent;
            while (index != B3_NULL_INDEX) {
                b3TreeNode node = nodes[index];
                b3TreeNode child1 = nodes[node.child1];
                b3TreeNode child2 = nodes[node.child2];
                setUnion(node.aabb, child1.aabb, child2.aabb);
                node.categoryBits = child1.categoryBits | child2.categoryBits;
                node.height = 1 + b3MaxInt(child1.height, child2.height);
                index = node.parent;
            }
        } else {
            tree.root = sibling;
            nodes[sibling].parent = B3_NULL_INDEX;
            freeNode(tree, parent);
        }
    }

    private static float perimeter(b3AABB aabb) {
        float x = aabb.upperBound.x - aabb.lowerBound.x;
        float y = aabb.upperBound.y - aabb.lowerBound.y;
        float z = aabb.upperBound.z - aabb.lowerBound.z;
        return 2.0f * (x * z + y * x + z * y);
    }

    private static float perimeterUnion(b3AABB a, b3AABB b) {
        float lowerX = b3MinFloat(a.lowerBound.x, b.lowerBound.x);
        float lowerY = b3MinFloat(a.lowerBound.y, b.lowerBound.y);
        float lowerZ = b3MinFloat(a.lowerBound.z, b.lowerBound.z);
        float x = b3MaxFloat(a.upperBound.x, b.upperBound.x) - lowerX;
        float y = b3MaxFloat(a.upperBound.y, b.upperBound.y) - lowerY;
        float z = b3MaxFloat(a.upperBound.z, b.upperBound.z) - lowerZ;
        return 2.0f * (x * z + y * x + z * y);
    }

    private static float centerDistanceSquared(b3AABB a, float x, float y, float z) {
        float dx = 0.5f * (a.upperBound.x + a.lowerBound.x) - x;
        float dy = 0.5f * (a.upperBound.y + a.lowerBound.y) - y;
        float dz = 0.5f * (a.upperBound.z + a.lowerBound.z) - z;
        return dx * dx + dy * dy + dz * dz;
    }

    private static void copyAABB(b3AABB out, b3AABB value) {
        out.lowerBound.set(value.lowerBound);
        out.upperBound.set(value.upperBound);
    }

    private static void setUnion(b3AABB out, b3AABB a, b3AABB b) {
        float lowerX = b3MinFloat(a.lowerBound.x, b.lowerBound.x);
        float lowerY = b3MinFloat(a.lowerBound.y, b.lowerBound.y);
        float lowerZ = b3MinFloat(a.lowerBound.z, b.lowerBound.z);
        float upperX = b3MaxFloat(a.upperBound.x, b.upperBound.x);
        float upperY = b3MaxFloat(a.upperBound.y, b.upperBound.y);
        float upperZ = b3MaxFloat(a.upperBound.z, b.upperBound.z);
        out.lowerBound.set(lowerX, lowerY, lowerZ);
        out.upperBound.set(upperX, upperY, upperZ);
    }

    private static boolean enlargeAABB(b3AABB a, b3AABB b) {
        boolean changed = false;
        if (b.lowerBound.x < a.lowerBound.x) {
            a.lowerBound.x = b.lowerBound.x;
            changed = true;
        }
        if (b.lowerBound.y < a.lowerBound.y) {
            a.lowerBound.y = b.lowerBound.y;
            changed = true;
        }
        if (b.lowerBound.z < a.lowerBound.z) {
            a.lowerBound.z = b.lowerBound.z;
            changed = true;
        }
        if (a.upperBound.x < b.upperBound.x) {
            a.upperBound.x = b.upperBound.x;
            changed = true;
        }
        if (a.upperBound.y < b.upperBound.y) {
            a.upperBound.y = b.upperBound.y;
            changed = true;
        }
        if (a.upperBound.z < b.upperBound.z) {
            a.upperBound.z = b.upperBound.z;
            changed = true;
        }
        return changed;
    }

    private static void requireValidAABB(b3AABB aabb) {
        if (aabb == null || !b3IsValidAABB(aabb)) {
            throw new IllegalArgumentException("invalid AABB");
        }
    }

    private static void requireLeaf(b3DynamicTree tree, int proxyId) {
        requireAllocated(tree, proxyId);
        if (!tree.nodes[proxyId].isLeaf()) {
            throw new IllegalArgumentException("dynamic tree proxy is not a leaf");
        }
    }

    private static void requireAllocated(b3DynamicTree tree, int nodeId) {
        if (tree == null || nodeId < 0 || nodeId >= tree.nodeCapacity || !tree.nodes[nodeId].isAllocated()) {
            throw new IllegalArgumentException("invalid dynamic tree node");
        }
    }
}
