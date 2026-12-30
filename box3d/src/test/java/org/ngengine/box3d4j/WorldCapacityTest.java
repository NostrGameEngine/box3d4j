// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_GRAPH_COLOR_COUNT;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_Enable;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3Recording_GetSize;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Move-event lifetime across sleep and restore, and a contact color exceeding 16-bit capacity.
 */
final class WorldCapacityTest {
    @Test
    void staleMoveIndexSleep() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        final int COUNT = 16;

        b3Sphere sphere = new b3Sphere(new b3Vec3(0.0f, 0.0f, 0.0f), 0.5f);
        b3BodyId[] bodyIds = new b3BodyId[COUNT];
        for (int i = 0; i < COUNT; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(2.0f * i, 10.0f, 0.0f);
            bodyIds[i] = b3CreateBody(worldId, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateSphereShape(bodyIds[i], shapeDef, sphere);
        }

        b3World_Step(worldId, 1.0f / 60.0f, 4);

        // Disable/enable leaves an index that now belongs to another body
        b3Body_Disable(bodyIds[0]);
        b3World_Step(worldId, 1.0f / 60.0f, 4);
        b3Body_Enable(bodyIds[0]);
        b3Body_SetAwake(bodyIds[0], false);
        assertTrue(b3Body_IsAwake(bodyIds[0]) == false);

        b3BodyEvents events = b3World_GetBodyEvents(worldId);
        assertTrue(events.moveCount == COUNT - 1);
        for (int i = 0; i < events.moveCount; ++i) {
            assertTrue(events.moveEvents[i].fellAsleep == false);
        }

        // Disable/enable leaves an index past the end of the events
        b3Body_Disable(bodyIds[15]);
        b3World_Step(worldId, 1.0f / 60.0f, 4);
        b3Body_Enable(bodyIds[15]);
        b3Body_SetAwake(bodyIds[15], false);
        assertTrue(b3Body_IsAwake(bodyIds[15]) == false);

        // A zero time step clears the events without assigning new indices
        b3World_Step(worldId, 1.0f / 60.0f, 4);
        b3World_Step(worldId, 0.0f, 4);
        b3Body_SetAwake(bodyIds[1], false);
        assertTrue(b3Body_IsAwake(bodyIds[1]) == false);
        assertTrue(b3World_GetBodyEvents(worldId).moveCount == 0);

        b3DestroyWorld(worldId);
    }

    @Test
    void sleepAfterRestore() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3Sphere sphere = new b3Sphere(new b3Vec3(0.0f, 0.0f, 0.0f), 0.5f);
        b3BodyId[] bodyIds = new b3BodyId[16];
        for (int i = 0; i < 16; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(2.0f * i, 10.0f, 0.0f);
            bodyIds[i] = b3CreateBody(worldId, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateSphereShape(bodyIds[i], shapeDef, sphere);
        }

        b3World_Step(worldId, 1.0f / 60.0f, 4);

        b3Recording rec = b3CreateRecording(0);
        assertTrue(rec != null);
        b3World_StartRecording(worldId, rec);
        b3Body_SetAwake(bodyIds[15], false);
        b3World_Step(worldId, 1.0f / 60.0f, 4);
        b3World_StopRecording(worldId);
        b3DestroyWorld(worldId);

        assertTrue(b3ValidateReplay(b3Recording_GetData(rec), b3Recording_GetSize(rec), 1));

        b3DestroyRecording(rec);
    }

    @Test
    void testOverflowColorLarge() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = b3Vec3_zero;
        worldDef.workerCount = 1;
        b3WorldId worldId = b3CreateWorld(worldDef);

        int side = 260;
        float spacing = 1.5f;
        float extent = 0.5f * spacing * side;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BodyId slabId = b3CreateBody(worldId, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull slab = b3MakeBoxHull(extent, 0.5f, extent);
        b3CreateHullShape(slabId, shapeDef, slab.base);

        bodyDef.position = new b3Pos(0.0f, 0.99f, 0.0f);
        b3BodyId bedId = b3CreateBody(worldId, bodyDef);
        shapeDef.updateBodyMass = false;
        for (int i = 0; i < side; ++i) {
            for (int j = 0; j < side; ++j) {
                b3Sphere sphere = new b3Sphere(
                        new b3Vec3(-extent + spacing * (i + 0.5f), 0.0f, -extent + spacing * (j + 0.5f)),
                        0.5f);
                b3CreateSphereShape(bedId, shapeDef, sphere);
            }
        }
        b3Body_ApplyMassFromShapes(bedId);

        for (int i = 0; i < 2; ++i) {
            b3World_Step(worldId, 1.0f / 60.0f, 4);
        }

        b3Counters counters = b3World_GetCounters(worldId);
        int overflowContacts = counters.colorCounts[B3_GRAPH_COLOR_COUNT - 1];

        b3DestroyWorld(worldId);

        assertTrue(overflowContacts > 0xffff);
    }
}
