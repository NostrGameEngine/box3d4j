package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Shape_AreContactEventsEnabled;
import static org.ngengine.box3d4j.B3.b3Shape_AreHitEventsEnabled;
import static org.ngengine.box3d4j.B3.b3Shape_ArePreSolveEventsEnabled;
import static org.ngengine.box3d4j.B3.b3Shape_AreSensorEventsEnabled;
import static org.ngengine.box3d4j.B3.b3Shape_EnableContactEvents;
import static org.ngengine.box3d4j.B3.b3Shape_EnableHitEvents;
import static org.ngengine.box3d4j.B3.b3Shape_EnablePreSolveEvents;
import static org.ngengine.box3d4j.B3.b3Shape_EnableSensorEvents;
import static org.ngengine.box3d4j.B3.b3Shape_GetName;
import static org.ngengine.box3d4j.B3.b3Shape_SetName;
import static org.ngengine.box3d4j.B3.b3World_EnableContinuous;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct ports of the current additions to upstream shape and world tests.
 */
final class ShapeWorldCurrentUpstreamTest {
    @Test
    void shapeNameTest() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.5f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            b3ShapeId shape = b3CreateSphereShape(body, shapeDef, sphere);
            assertEquals("", b3Shape_GetName(shape));

            shapeDef.name = "box";
            b3ShapeId named = b3CreateSphereShape(body, shapeDef, sphere);
            assertEquals("box", b3Shape_GetName(named));
            b3Shape_SetName(shape, "wheel");
            assertEquals("wheel", b3Shape_GetName(shape));
            b3Shape_SetName(shape, "abcdefghijklmnopqrstuvwxyz");
            assertEquals("abcdefghijklmnopqrstuvwxyz", b3Shape_GetName(shape));
            b3Shape_SetName(shape, null);
            assertEquals("", b3Shape_GetName(shape));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void shapeFlagsTest() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.enableSensorEvents = true;
            shapeDef.enableContactEvents = true;
            shapeDef.enableHitEvents = true;
            shapeDef.enablePreSolveEvents = true;
            b3ShapeId shape = b3CreateSphereShape(body, shapeDef,
                    new b3Sphere(new b3Vec3(), 0.5f));
            assertFlags(shape, true, true, true, true);
            b3Shape_EnableSensorEvents(shape, false);
            assertFlags(shape, false, true, true, true);
            b3Shape_EnableSensorEvents(shape, true);
            b3Shape_EnableHitEvents(shape, false);
            assertFlags(shape, true, true, false, true);
            b3Shape_EnableContactEvents(shape, false);
            b3Shape_EnablePreSolveEvents(shape, false);
            assertFlags(shape, true, false, false, false);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void testContinuousMoveEvent() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3World_EnableContinuous(world, true);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_staticBody;
            b3BodyId wall = b3CreateBody(world, bodyDef);
            b3CreateHullShape(wall, b3DefaultShapeDef(), b3MakeBoxHull(0.1f, 5.0f, 5.0f).base);

            bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.gravityScale = 0.0f;
            bodyDef.position = new b3Pos(3, 0, 0);
            bodyDef.linearVelocity = new b3Vec3(-30, 0, 0);
            b3BodyId ball = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            b3CreateSphereShape(ball, shapeDef, new b3Sphere(new b3Vec3(), 0.25f));

            boolean haveMove = false;
            for (int step = 0; step < 30; ++step) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                b3WorldTransform transform = b3Body_GetTransform(ball);
                b3BodyEvents events = b3World_GetBodyEvents(world);
                for (int i = 0; i < events.moveCount; ++i) {
                    b3BodyMoveEvent event = events.moveEvents[i];
                    if (!same(event.bodyId, ball)) {
                        continue;
                    }
                    haveMove = true;
                    assertEquals(transform.p.x, event.transform.p.x);
                    assertEquals(transform.p.y, event.transform.p.y);
                    assertEquals(transform.p.z, event.transform.p.z);
                    assertEquals(transform.q.v.x, event.transform.q.v.x);
                    assertEquals(transform.q.v.y, event.transform.q.v.y);
                    assertEquals(transform.q.v.z, event.transform.q.v.z);
                    assertEquals(transform.q.s, event.transform.q.s);
                }
            }
            assertTrue(haveMove);
            double finalX = b3Body_GetPosition(ball).x;
            assertTrue(0.2f < finalX && finalX < 0.8f, "final x=" + finalX);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void assertFlags(b3ShapeId shape, boolean sensor, boolean contact,
            boolean hit, boolean preSolve) {
        assertEquals(sensor, b3Shape_AreSensorEventsEnabled(shape));
        assertEquals(contact, b3Shape_AreContactEventsEnabled(shape));
        assertEquals(hit, b3Shape_AreHitEventsEnabled(shape));
        assertEquals(preSolve, b3Shape_ArePreSolveEventsEnabled(shape));
    }

    private static boolean same(b3BodyId a, b3BodyId b) {
        return a.index1 == b.index1 && a.world0 == b.world0 && a.generation == b.generation;
    }
}
