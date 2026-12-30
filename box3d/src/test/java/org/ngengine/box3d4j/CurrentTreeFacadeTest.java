package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3DynamicTree_BoxCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_CreateProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Destroy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_DestroyProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_EnlargeProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetAABB;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetAreaRatio;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetCategoryBits;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetHeight;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetRootBounds;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetUserData;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Load;
import static org.ngengine.box3d4j.B3.b3DynamicTree_MoveProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Query;
import static org.ngengine.box3d4j.B3.b3DynamicTree_QueryClosest;
import static org.ngengine.box3d4j.B3.b3DynamicTree_RayCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Rebuild;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Save;
import static org.ngengine.box3d4j.B3.b3DynamicTree_SetCategoryBits;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Validate;
import static org.ngengine.box3d4j.B3.b3DynamicTree_ValidateNoMoved;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

final class CurrentTreeFacadeTest {
    @TempDir
    Path directory;

    @Test
    void proxyAccessUsesColdStorageAfterNodeReorderingAndCopiesBounds() throws Exception {
        b3DynamicTree tree = B3PairedTree.create(1);
        int[] ids = new int[32];
        for (int i = 0; i < ids.length; i++) {
            ids[i] = b3DynamicTree_CreateProxy(tree, bounds(i), 1L << (i % 8), 0xfedcba9800000000L | i);
        }
        for (int i = 0; i < ids.length; i += 2) {
            b3DynamicTree_DestroyProxy(tree, ids[i]);
        }
        b3DynamicTree_Rebuild(tree, true);
        for (int i = 1; i < ids.length; i += 2) {
            assertEquals(0xfedcba9800000000L | i, b3DynamicTree_GetUserData(tree, ids[i]));
            assertEquals(1L << (i % 8), b3DynamicTree_GetCategoryBits(tree, ids[i]));
            b3AABB copy = b3DynamicTree_GetAABB(tree, ids[i]);
            assertEquals(i * 2, copy.lowerBound.x);
            copy.lowerBound.x = -100;
            assertEquals(i * 2, b3DynamicTree_GetAABB(tree, ids[i]).lowerBound.x);
        }
        int proxy = ids[7];
        b3DynamicTree_SetCategoryBits(tree, proxy, 1L << 63);
        List<Integer> selected = new ArrayList<>();
        b3DynamicTree_Query(tree, new b3AABB(new b3Vec3(-100, -100, -100), new b3Vec3(100, 100, 100)),
                1L << 63, true, (int id, long user, Object context) -> selected.add(id), null);
        assertEquals(List.of(proxy), selected);
        b3DynamicTree_MoveProxy(tree, proxy, bounds(100));
        assertEquals(200, b3DynamicTree_GetAABB(tree, proxy).lowerBound.x);
        b3DynamicTree_EnlargeProxy(tree, proxy, new b3AABB(new b3Vec3(199, -1, -1), new b3Vec3(202, 2, 2)));
        b3DynamicTree_Rebuild(tree, false);
        b3DynamicTree_Validate(tree);
        b3DynamicTree_ValidateNoMoved(tree);
        Path file = directory.resolve("paired-tree.bin");
        byte[] expected = B3PairedTree.save(tree);
        b3DynamicTree_Save(tree, file.toString());
        assertArrayEquals(expected, Files.readAllBytes(file));
        b3DynamicTree restored = b3DynamicTree_Load(file.toString(), .5f);
        assertEquals(B3PairedTree.VERSION, restored.version);
        assertEquals(99.5f, b3DynamicTree_GetAABB(restored, proxy).lowerBound.x);
        assertEquals(0xfedcba9800000007L, b3DynamicTree_GetUserData(restored, proxy));
        b3DynamicTree_Validate(restored);
        b3DynamicTree_Destroy(restored);
        assertEquals(0, restored.version);
        assertNull(restored.proxies);
        assertNull(restored.parents);
    }

    @Test
    void currentEmptyTreePreservesPublicCallbackAndDistanceValidation() {
        b3DynamicTree tree = B3PairedTree.create(1);
        assertEquals(0, b3DynamicTree_GetHeight(tree));
        assertEquals(0, b3DynamicTree_GetAreaRatio(tree));
        assertEquals(0, b3DynamicTree_GetRootBounds(tree).lowerBound.x);
        assertThrows(IllegalArgumentException.class,
                () -> b3DynamicTree_Query(tree, bounds(0), -1L, false, null, null));
        assertThrows(IllegalArgumentException.class,
                () -> b3DynamicTree_QueryClosest(tree, b3Vec3_zero, -1L, false,
                        (float distance, int id, long user, Object context) -> distance, null, new float[0]));
        assertThrows(IllegalArgumentException.class,
                () -> b3DynamicTree_RayCast(tree, new b3RayCastInput(), -1L, false, null, null));
        assertThrows(IllegalArgumentException.class,
                () -> b3DynamicTree_BoxCast(tree, new b3BoxCastInput(), -1L, false, null, null));
    }

    private static b3AABB bounds(int index) {
        return new b3AABB(new b3Vec3(2 * index, 0, 0), new b3Vec3(2 * index + 1, 1, 1));
    }
}
