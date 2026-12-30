package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3GetWorldCount;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;

final class WorldRegistryWorkerOwnershipTest {
    @Test
    void growthPreservesWorldOwnedWorkersAndDestroyActuallyJoinsThem() {
        synchronized (B3WorldPort.class) {
            int originalCount = b3GetWorldCount();
            Set<Thread> previous = workers();
            List<b3WorldId> worlds = new ArrayList<>();
            Set<Thread> owned = new HashSet<>();
            try {
                b3WorldDef parallel = b3DefaultWorldDef();
                parallel.workerCount = 3;
                b3WorldId world = b3CreateWorld(parallel);
                worlds.add(world);
                owned = workers();
                owned.removeAll(previous);
                assertEquals(2, owned.size());
                for (Thread thread : owned) {
                    assertTrue(thread.isAlive());
                }

                b3BodyDef definition = b3DefaultBodyDef();
                definition.type = b3_dynamicBody;
                definition.position = new b3Pos(0, 5, 0);
                b3BodyId body = b3CreateBody(world, definition);
                b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
                for (int index = 1; index < 129; index++) {
                    worlds.add(b3CreateWorld(b3DefaultWorldDef()));
                }
                assertEquals(originalCount + 129, b3GetWorldCount());
                for (int step = 0; step < 6; step++) {
                    b3World_Step(world, 1.0f / 60.0f, 2);
                }
                assertTrue(b3Body_GetPosition(body).y < 5);
                for (Thread thread : owned) {
                    assertTrue(thread.isAlive());
                }
            } finally {
                for (int index = worlds.size() - 1; index >= 0; index--) {
                    b3DestroyWorld(worlds.get(index));
                }
            }
            assertEquals(originalCount, b3GetWorldCount());
            for (Thread thread : owned) {
                assertFalse(thread.isAlive(), "World disposal must join its actual worker");
            }
        }
    }

    private static Set<Thread> workers() {
        Set<Thread> result = new HashSet<>();
        for (Thread thread : Thread.getAllStackTraces().keySet()) {
            if (thread.getName().startsWith("box3d_worker_") && thread.isAlive()) {
                result.add(thread);
            }
        }
        return result;
    }
}
