package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class ContactRecyclingDiagnosticsTest {
    @Test
    void recycledCountsArePerStepAndWorldAndAgreeAcrossWorkers() {
        assertEquals(runRestingPair(1, 1), runRestingPair(4, 1));
        assertEquals(runRestingPair(1, 8), runRestingPair(4, 8));
    }

    private static int runRestingPair(int workers, int grid) {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.workerCount = workers;
        definition.enableSleep = false;
        b3WorldId world = b3CreateWorld(definition);
        b3WorldId other = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.position = new b3Pos(0, -0.5f, 0);
            b3BodyId ground = b3CreateBody(world, bodyDefinition);
            b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(2 * grid, 0.5f, 2 * grid).base);
            b3BodyId[] bodies = new b3BodyId[grid * grid];
            for (int z = 0; z < grid; z++) {
                for (int x = 0; x < grid; x++) {
                    bodyDefinition = b3DefaultBodyDef();
                    bodyDefinition.type = b3_dynamicBody;
                    bodyDefinition.position = new b3Pos(2.5f * (x - .5f * (grid - 1)), 0.5f,
                            2.5f * (z - .5f * (grid - 1)));
                    b3BodyId body = b3CreateBody(world, bodyDefinition);
                    bodies[z * grid + x] = body;
                    b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
                }
            }

            int total = 0;
            for (int step = 0; step < 60; step++) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                int count = b3World_GetCounters(world).recycledContactCount;
                assertTrue(count >= 0 && count <= bodies.length);
                total += count;
                assertEquals(0, b3World_GetCounters(other).recycledContactCount);
            }
            assertEquals(59 * bodies.length, total, "Stationary pairs recycle after their first update");
            for (b3BodyId body : bodies) {
                b3Pos position = b3Body_GetPosition(body);
                position.y = 10;
                b3Body_SetTransform(body, position, b3Quat_identity);
            }
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertEquals(0, b3World_GetCounters(world).recycledContactCount);
            return total;
        } finally {
            b3DestroyWorld(other);
            b3DestroyWorld(world);
        }
    }
}
