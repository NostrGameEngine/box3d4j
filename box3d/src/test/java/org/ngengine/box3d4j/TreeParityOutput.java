package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetAreaRatio;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetByteCount;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetHeight;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetRootBounds;
import static org.ngengine.box3d4j.B3.b3_bodyTypeCount;

import java.util.List;
import java.util.Locale;

final class TreeParityOutput {
    private TreeParityOutput() {
    }

    static void nodes(List<String> lines, b3TreeNode[] nodes, int count, int[] parents) {
        for (int i = 0; i < count; ++i) {
            b3TreeNode n = nodes[i];
            String line = format("node %d %08x %d %08x %08x %08x %08x %08x %08x", i,
                    n.flagIndex, n.rawValue(), bits(n.aabb.lowerBound.x), bits(n.aabb.lowerBound.y),
                    bits(n.aabb.lowerBound.z), bits(n.aabb.upperBound.x), bits(n.aabb.upperBound.y),
                    bits(n.aabb.upperBound.z));
            if (parents != null) {
                line += " " + parents[i];
            }
            lines.add(line);
        }
    }

    static void tree(List<String> lines, b3DynamicTree t) {
        b3AABB root = b3DynamicTree_GetRootBounds(t);
        lines.add(format("tree %016x %d %d %d %d %d %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %d",
                t.version, t.nodeEnd, t.nodeCapacity, t.pairFreeList, t.proxyCount, t.proxyCapacity,
                t.proxyFreeList, t.rebuildCapacity, t.dfsOrdered ? 1 : 0, b3DynamicTree_GetHeight(t),
                bits(b3DynamicTree_GetAreaRatio(t)), bits(root.lowerBound.x), bits(root.lowerBound.y),
                bits(root.lowerBound.z), bits(root.upperBound.x), bits(root.upperBound.y),
                bits(root.upperBound.z), b3DynamicTree_GetByteCount(t)));
        nodes(lines, t.nodes, t.nodeEnd, t.parents);
        for (int i = 0; i < t.proxyCapacity; ++i) {
            b3TreeProxy p = t.proxies[i];
            lines.add(format("proxy %d %016x %016x %d %d", i, p.userData, p.categoryBits, p.node, p.next));
        }
    }

    static int countMoved(b3BroadPhase bp) {
        int count = 0;
        for (b3DynamicTree t : bp.trees) {
            for (b3TreeProxy p : t.proxies) {
                if (p.node != B3_NULL_INDEX && (t.nodes[p.node].flagIndex & B3PairedTree.MOVED) != 0) {
                    count++;
                }
            }
        }
        return count;
    }

    static void moved(List<String> lines, b3BroadPhase bp) {
        lines.add("moves " + countMoved(bp));
        for (int type = 0; type < b3_bodyTypeCount; ++type) {
            b3DynamicTree t = bp.trees[type];
            int[] ids = new int[t.proxyCount + 1];
            int count = B3PairedTree.gatherMoved(t, ids);
            for (int i = 0; i < count; ++i) {
                lines.add(format("move %d %d %d", type, i, ids[i]));
            }
        }
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }
}
