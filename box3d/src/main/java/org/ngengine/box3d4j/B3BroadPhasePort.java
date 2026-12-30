package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PROXY_ID;
import static org.ngengine.box3d4j.B3.B3_PROXY_KEY;
import static org.ngengine.box3d4j.B3.B3_PROXY_TYPE;
import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;
import static org.ngengine.box3d4j.B3.b3ClearBit;
import static org.ngengine.box3d4j.B3.b3CreateSet;
import static org.ngengine.box3d4j.B3.b3DestroyBitSet;
import static org.ngengine.box3d4j.B3.b3DestroySet;
import static org.ngengine.box3d4j.B3.b3DynamicTree_CreateProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Destroy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_DestroyProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_EnlargeProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetAABB;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetUserData;
import static org.ngengine.box3d4j.B3.b3DynamicTree_MoveProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Validate;
import static org.ngengine.box3d4j.B3.b3DynamicTree_ValidateNoEnlarged;
import static org.ngengine.box3d4j.B3.b3GetBit;
import static org.ngengine.box3d4j.B3.b3MaxInt;
import static org.ngengine.box3d4j.B3.b3SetBitGrow;
import static org.ngengine.box3d4j.B3.b3_bodyTypeCount;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import java.util.ArrayList;

/**
 * Direct translation of broad-phase proxy ownership and move buffering.
 */
final class B3BroadPhasePort {
    private B3BroadPhasePort() {
    }

    static b3BroadPhase create(b3Capacity capacity) {
        return createCurrent(capacity);
    }

    static b3BroadPhase createCurrent(b3Capacity capacity) {
        b3Capacity source = capacity == null ? new b3Capacity() : capacity;
        b3BroadPhase broadPhase = new b3BroadPhase();
        broadPhase.pairSet = b3CreateSet(b3MaxInt(32, 2 * source.contactCount));
        broadPhase.trees[b3_staticBody] = B3PairedTree.create(b3MaxInt(16, source.staticShapeCount));
        broadPhase.trees[b3_kinematicBody] = B3PairedTree.create(16);
        broadPhase.trees[b3_dynamicBody] = B3PairedTree.create(b3MaxInt(16, source.dynamicShapeCount));
        return broadPhase;
    }

    private static boolean current(b3BroadPhase broadPhase) {
        return broadPhase.trees[b3_dynamicBody].version == B3PairedTree.VERSION;
    }

    static void destroy(b3BroadPhase broadPhase) {
        for (int i = 0; i < b3_bodyTypeCount; ++i) {
            if (broadPhase.trees[i] != null) {
                b3DynamicTree_Destroy(broadPhase.trees[i]);
            }
            if (broadPhase.movedProxies[i] != null) {
                b3DestroyBitSet(broadPhase.movedProxies[i]);
            }
        }
        broadPhase.trees = new b3DynamicTree[b3_bodyTypeCount];
        broadPhase.movedProxies = new b3BitSet[b3_bodyTypeCount];
        broadPhase.moveArray.clear();
        if (broadPhase.pairSet != null) {
            b3DestroySet(broadPhase.pairSet);
        }
        broadPhase.pairSet = null;
        broadPhase.moveResults = null;
        broadPhase.movePairs = null;
        broadPhase.movePairCapacity = 0;
        broadPhase.movePairIndex = 0;
        broadPhase.movedSiblings = null;
    }

    static int createProxy(b3BroadPhase broadPhase, int proxyType, b3AABB aabb,
            long categoryBits, int shapeIndex, boolean forcePairCreation) {
        requireType(proxyType);
        if (current(broadPhase)) {
            int proxyId = B3PairedTree.createProxy(broadPhase.trees[proxyType], aabb, categoryBits,
                    shapeIndex, proxyType != b3_staticBody || forcePairCreation);
            return B3_PROXY_KEY(proxyId, proxyType);
        }
        int proxyId = b3DynamicTree_CreateProxy(broadPhase.trees[proxyType], aabb, categoryBits, shapeIndex);
        int proxyKey = B3_PROXY_KEY(proxyId, proxyType);
        if (proxyType != b3_staticBody || forcePairCreation) {
            bufferMove(broadPhase, proxyKey);
        }
        return proxyKey;
    }

    static void destroyProxy(b3BroadPhase broadPhase, int proxyKey) {
        if (!current(broadPhase)) {
            unbufferMove(broadPhase, proxyKey);
        }
        int type = B3_PROXY_TYPE(proxyKey);
        requireType(type);
        b3DynamicTree_DestroyProxy(broadPhase.trees[type], B3_PROXY_ID(proxyKey));
    }

    static void moveProxy(b3BroadPhase broadPhase, int proxyKey, b3AABB aabb) {
        int type = B3_PROXY_TYPE(proxyKey);
        requireType(type);
        if (current(broadPhase)) {
            B3PairedTree.moveProxy(broadPhase.trees[type], B3_PROXY_ID(proxyKey), aabb, true);
            return;
        }
        b3DynamicTree_MoveProxy(broadPhase.trees[type], B3_PROXY_ID(proxyKey), aabb);
        bufferMove(broadPhase, proxyKey);
    }

    static void enlargeProxy(b3BroadPhase broadPhase, int proxyKey, b3AABB aabb) {
        if (proxyKey == B3_NULL_INDEX) {
            throw new IllegalArgumentException("null broad-phase proxy");
        }
        int type = B3_PROXY_TYPE(proxyKey);
        requireType(type);
        if (type == b3_staticBody) {
            throw new IllegalArgumentException("static proxies cannot be enlarged");
        }
        if (current(broadPhase)) {
            B3PairedTree.markMovedConcurrent(broadPhase.trees[type], B3_PROXY_ID(proxyKey), aabb);
            return;
        }
        b3DynamicTree_EnlargeProxy(broadPhase.trees[type], B3_PROXY_ID(proxyKey), aabb);
        bufferMove(broadPhase, proxyKey);
    }

    static void touchProxy(b3BroadPhase broadPhase, int proxyKey) {
        if (proxyKey == B3_NULL_INDEX) {
            return;
        }
        int type = B3_PROXY_TYPE(proxyKey);
        requireType(type);
        int proxyId = B3_PROXY_ID(proxyKey);
        if (current(broadPhase)) {
            B3PairedTree.markMoved(broadPhase.trees[type], proxyId);
            return;
        }
        if (proxyId < 0 || proxyId >= broadPhase.trees[type].nodeCapacity
                || !broadPhase.trees[type].nodes[proxyId].isAllocated()) {
            throw new IllegalArgumentException("invalid broad-phase proxy");
        }
        bufferMove(broadPhase, proxyKey);
    }

    static int getShapeIndex(b3BroadPhase broadPhase, int proxyKey) {
        int type = B3_PROXY_TYPE(proxyKey);
        requireType(type);
        return (int) b3DynamicTree_GetUserData(broadPhase.trees[type], B3_PROXY_ID(proxyKey));
    }

    static boolean testOverlap(b3BroadPhase broadPhase, int proxyKeyA, int proxyKeyB) {
        b3AABB a = b3DynamicTree_GetAABB(broadPhase.trees[B3_PROXY_TYPE(proxyKeyA)], B3_PROXY_ID(proxyKeyA));
        b3AABB b = b3DynamicTree_GetAABB(broadPhase.trees[B3_PROXY_TYPE(proxyKeyB)], B3_PROXY_ID(proxyKeyB));
        return b3AABB_Overlaps(a, b);
    }

    static void validate(b3BroadPhase broadPhase, boolean noEnlarged) {
        if (noEnlarged) {
            for (int i = 0; i < b3_bodyTypeCount; ++i) {
                b3DynamicTree_ValidateNoEnlarged(broadPhase.trees[i]);
            }
        } else {
            b3DynamicTree_Validate(broadPhase.trees[b3_dynamicBody]);
            b3DynamicTree_Validate(broadPhase.trees[b3_kinematicBody]);
        }
        if (current(broadPhase)) {
            return;
        }
        for (int type = 0; type < b3_bodyTypeCount; ++type) {
            b3BitSet bits = broadPhase.movedProxies[type];
            for (int proxyId = 0; proxyId < bits.blockCount * 64; ++proxyId) {
                boolean listed = broadPhase.moveArray.contains(B3_PROXY_KEY(proxyId, type));
                if (b3GetBit(bits, proxyId) != listed) {
                    throw new IllegalStateException("broad-phase move buffer invariant failed");
                }
            }
        }
    }

    private static void bufferMove(b3BroadPhase broadPhase, int proxyKey) {
        int type = B3_PROXY_TYPE(proxyKey);
        int proxyId = B3_PROXY_ID(proxyKey);
        if (!b3GetBit(broadPhase.movedProxies[type], proxyId)) {
            b3SetBitGrow(broadPhase.movedProxies[type], proxyId);
            broadPhase.moveArray.add(proxyKey);
        }
    }

    private static void unbufferMove(b3BroadPhase broadPhase, int proxyKey) {
        int type = B3_PROXY_TYPE(proxyKey);
        int proxyId = B3_PROXY_ID(proxyKey);
        b3BitSet set = broadPhase.movedProxies[type];
        if (!b3GetBit(set, proxyId)) {
            return;
        }
        b3ClearBit(set, proxyId);
        for (int i = 0; i < broadPhase.moveArray.size(); ++i) {
            if (broadPhase.moveArray.get(i) == proxyKey) {
                int last = broadPhase.moveArray.size() - 1;
                broadPhase.moveArray.set(i, broadPhase.moveArray.get(last));
                broadPhase.moveArray.remove(last);
                break;
            }
        }
    }

    private static void requireType(int type) {
        if (type < 0 || type >= b3_bodyTypeCount) {
            throw new IllegalArgumentException("invalid proxy type");
        }
    }
}
