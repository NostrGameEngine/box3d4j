package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_GetBounds;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

final class WorldQueryTest {
    @Test
    void callbackCanTerminateOneTreeAndReturnedBoundsAreCopied() {
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId b = b3CreateBody(w, b3DefaultBodyDef());
            b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            List<Integer> ids = new ArrayList<>();
            b3World_OverlapAABB(w, new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(2, 2, 2)),
                    b3DefaultQueryFilter(), (b3ShapeId id, Object c) -> {
                        ids.add(id.index1);
                        return false;
                    }, null);
            assertEquals(List.of(1), ids);
            b3AABB bounds = b3World_GetBounds(w);
            bounds.lowerBound.x = 99;
            assertNotEquals(99, b3World_GetBounds(w).lowerBound.x);
        } finally {
            b3DestroyWorld(w);
        }
    }
}
