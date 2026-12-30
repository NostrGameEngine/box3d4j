package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_DYNAMIC_TREE_VERSION;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PROXY_ID;
import static org.ngengine.box3d4j.B3.B3_PROXY_KEY;
import static org.ngengine.box3d4j.B3.B3_PROXY_TYPE;
import static org.ngengine.box3d4j.B3.b3BroadPhase_CreateProxy;
import static org.ngengine.box3d4j.B3.b3BroadPhase_DestroyProxy;
import static org.ngengine.box3d4j.B3.b3BroadPhase_GetShapeIndex;
import static org.ngengine.box3d4j.B3.b3BroadPhase_MoveProxy;
import static org.ngengine.box3d4j.B3.b3BroadPhase_TestOverlap;
import static org.ngengine.box3d4j.B3.b3CreateBroadPhase;
import static org.ngengine.box3d4j.B3.b3DestroyBroadPhase;
import static org.ngengine.box3d4j.B3.b3ValidateBroadPhase;
import static org.ngengine.box3d4j.B3.b3_bodyTypeCount;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class BroadPhaseTest {
    @Test
    void proxyKeysEncodeTypeAndMovedFlagsAreIdempotent() {
        b3BroadPhase broadPhase = b3CreateBroadPhase(new b3Capacity());
        int staticKey = b3BroadPhase_CreateProxy(broadPhase, b3_staticBody,
                new b3AABB(new b3Vec3(-1, -1, -1), new b3Vec3(1, 1, 1)), 1L, 10, false);
        int dynamicKey = b3BroadPhase_CreateProxy(broadPhase, b3_dynamicBody,
                new b3AABB(new b3Vec3(0, -1, -1), new b3Vec3(2, 1, 1)), 2L, 20, false);
        assertEquals(b3_staticBody, B3_PROXY_TYPE(staticKey));
        assertEquals(b3_dynamicBody, B3_PROXY_TYPE(dynamicKey));
        assertEquals(B3_DYNAMIC_TREE_VERSION, broadPhase.trees[b3_dynamicBody].version);
        assertFalse(moved(broadPhase, staticKey));
        assertTrue(moved(broadPhase, dynamicKey));
        assertEquals(1, movedCount(broadPhase));
        b3BroadPhase_MoveProxy(broadPhase, dynamicKey,
                new b3AABB(new b3Vec3(1, -1, -1), new b3Vec3(3, 1, 1)));
        assertEquals(1, movedCount(broadPhase));
        assertTrue(b3BroadPhase_TestOverlap(broadPhase, staticKey, dynamicKey));
        assertEquals(20, b3BroadPhase_GetShapeIndex(broadPhase, dynamicKey));
        b3ValidateBroadPhase(broadPhase);
        b3DestroyBroadPhase(broadPhase);
    }

    @Test
    void destroyingMovedProxyReleasesItsSlotWithoutClearingOtherTrees() {
        b3BroadPhase broadPhase = b3CreateBroadPhase(new b3Capacity());
        int a = b3BroadPhase_CreateProxy(broadPhase, b3_dynamicBody,
                new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)), 1L, 1, false);
        int b = b3BroadPhase_CreateProxy(broadPhase, b3_kinematicBody,
                new b3AABB(new b3Vec3(3, 0, 0), new b3Vec3(4, 1, 1)), 1L, 2, false);
        assertEquals(2, movedCount(broadPhase));
        b3BroadPhase_DestroyProxy(broadPhase, a);
        assertEquals(1, movedCount(broadPhase));
        assertEquals(B3_NULL_INDEX, broadPhase.trees[b3_dynamicBody].proxies[B3_PROXY_ID(a)].node);
        assertTrue(moved(broadPhase, b));
        int reused = b3BroadPhase_CreateProxy(broadPhase, b3_dynamicBody,
                new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)), 1L, 3, false);
        assertEquals(a, reused);
        assertEquals(2, movedCount(broadPhase));
        b3ValidateBroadPhase(broadPhase);
        b3DestroyBroadPhase(broadPhase);
    }

    private static boolean moved(b3BroadPhase broadPhase, int key) {
        b3DynamicTree tree = broadPhase.trees[B3_PROXY_TYPE(key)];
        int node = tree.proxies[B3_PROXY_ID(key)].node;
        return node != B3_NULL_INDEX && (tree.nodes[node].flagIndex & B3PairedTree.MOVED) != 0;
    }

    private static int movedCount(b3BroadPhase broadPhase) {
        int count = 0;
        for (int type = 0; type < b3_bodyTypeCount; type++) {
            b3DynamicTree tree = broadPhase.trees[type];
            for (int proxy = 0; proxy < tree.proxyCapacity; proxy++) {
                if (moved(broadPhase, B3_PROXY_KEY(proxy, type))) {
                    count++;
                }
            }
        }
        return count;
    }
}
