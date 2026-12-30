package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3DynamicTree_BoxCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Create;
import static org.ngengine.box3d4j.B3.b3DynamicTree_CreateProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_DestroyProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetHeight;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetProxyCount;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetUserData;
import static org.ngengine.box3d4j.B3.b3DynamicTree_MoveProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Query;
import static org.ngengine.box3d4j.B3.b3DynamicTree_QueryClosest;
import static org.ngengine.box3d4j.B3.b3DynamicTree_RayCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Rebuild;
import static org.ngengine.box3d4j.B3.b3DynamicTree_SetCategoryBits;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Validate;
import static org.ngengine.box3d4j.B3.b3DynamicTree_ValidateNoEnlarged;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class DynamicTreeTest {
    @Test
    void proxiesMutateFilterAndReusePooledNodes() {
        b3DynamicTree tree = b3DynamicTree_Create(1);
        assertEquals(0, b3DynamicTree_GetHeight(tree));
        int first = b3DynamicTree_CreateProxy(tree,
                new b3AABB(new b3Vec3(-1, -1, -1), new b3Vec3(1, 1, 1)), 1L, 11L);
        int second = b3DynamicTree_CreateProxy(tree,
                new b3AABB(new b3Vec3(3, -1, -1), new b3Vec3(5, 1, 1)), 2L, 22L);
        assertEquals(2, b3DynamicTree_GetProxyCount(tree));
        assertEquals(11L, b3DynamicTree_GetUserData(tree, first));
        int[] matches = { 0 };
        b3TreeStats stats = b3DynamicTree_Query(tree,
                new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(6, 2, 2)), 1L, false,
                (int proxyId, long userData, Object context) -> {
                    matches[0] += 1;
                    return true;
                }, null);
        assertEquals(1, matches[0]);
        assertEquals(1, stats.leafVisits);
        b3DynamicTree_MoveProxy(tree, second,
                new b3AABB(new b3Vec3(-5, -1, -1), new b3Vec3(-3, 1, 1)));
        b3DynamicTree_SetCategoryBits(tree, second, 1L);
        b3DynamicTree_DestroyProxy(tree, first);
        int reused = b3DynamicTree_CreateProxy(tree,
                new b3AABB(new b3Vec3(7, 0, 0), new b3Vec3(8, 1, 1)), 4L, 33L);
        assertEquals(first, reused);
        b3DynamicTree_Validate(tree);
    }

    @Test
    void closestRayBoxAndRebuildExposeTraversalStatistics() {
        b3DynamicTree tree = b3DynamicTree_Create(4);
        for (int i = 0; i < 8; ++i) {
            b3DynamicTree_CreateProxy(tree,
                    new b3AABB(new b3Vec3(i, 0, 0), new b3Vec3(i + 0.5f, 1, 1)), -1L, i);
        }
        float[] minimum = { Float.MAX_VALUE };
        b3TreeStats closest = b3DynamicTree_QueryClosest(tree, new b3Vec3(2.25f, 0.5f, 0.5f), -1L, false,
                (float current, int proxyId, long userData, Object context) -> 0.0f, null, minimum);
        assertEquals(0.0f, minimum[0]);
        assertTrue(closest.leafVisits > 0);
        b3TreeStats ray = b3DynamicTree_RayCast(tree,
                new b3RayCastInput(new b3Vec3(-1, 0.5f, 0.5f), new b3Vec3(10, 0, 0), 1), -1L, false,
                (b3RayCastInput input, int proxyId, long userData, Object context) -> 0.0f, null);
        assertEquals(1, ray.leafVisits);
        b3TreeStats box = b3DynamicTree_BoxCast(tree,
                new b3BoxCastInput(new b3AABB(new b3Vec3(-1, 0, 0), new b3Vec3(-0.5f, 1, 1)),
                        new b3Vec3(10, 0, 0), 1),
                -1L, false,
                (b3BoxCastInput input, int proxyId, long userData, Object context) -> 0.0f, null);
        assertEquals(1, box.leafVisits);
        assertEquals(8, b3DynamicTree_Rebuild(tree, true));
        b3DynamicTree_ValidateNoEnlarged(tree);
    }

    @Test
    void nestedQueriesKeepIndependentScratchStacks() {
        b3DynamicTree tree = b3DynamicTree_Create(8);
        for (int i = 0; i < 8; ++i) {
            b3DynamicTree_CreateProxy(tree,
                    new b3AABB(new b3Vec3(i, 0, 0), new b3Vec3(i + 0.5f, 1, 1)), -1L, i);
        }
        b3AABB all = new b3AABB(new b3Vec3(-1, -1, -1), new b3Vec3(9, 2, 2));
        int[] outerVisits = { 0 };
        int[] innerVisits = { 0 };
        b3DynamicTree_Query(tree, all, -1L, false, (int proxyId, long userData, Object context) -> {
            outerVisits[0] += 1;
            b3DynamicTree_Query(tree, all, -1L, false,
                    (int innerProxy, long innerData, Object innerContext) -> {
                        innerVisits[0] += 1;
                        return true;
                    }, null);
            return true;
        }, null);
        assertEquals(8, outerVisits[0]);
        assertEquals(64, innerVisits[0]);
    }
}
