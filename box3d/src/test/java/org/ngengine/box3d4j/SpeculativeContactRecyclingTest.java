package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CollideCapsuleAndSphere;
import static org.ngengine.box3d4j.B3.b3CollideSpheres;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_SetDensity;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_SetPreSolveCallback;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class SpeculativeContactRecyclingTest {
    @Test
    void roundShapesProducePointsThroughoutTheSpeculativeMargin() {
        float speculative = 4 * B3_LINEAR_SLOP();
        for (float gap : new float[] { 0, 0.25f * speculative, 0.75f * speculative }) {
            b3LocalManifold manifold = new b3LocalManifold();
            b3Sphere small = new b3Sphere(new b3Vec3(), 0.25f);
            b3CollideSpheres(manifold, 4, new b3Sphere(new b3Vec3(), 0.5f), small,
                    new b3Transform(new b3Vec3(0, 0.75f + gap, 0), b3Quat_identity));
            assertEquals(1, manifold.pointCount, "sphere margin gap=" + gap);
            assertEquals(gap, manifold.points[0].separation, 1e-4f);
            manifold.pointCount = 0;
            b3CollideCapsuleAndSphere(manifold, 4,
                    new b3Capsule(new b3Vec3(-0.5f, 0, 0), new b3Vec3(0.5f, 0, 0), 0.25f),
                    small, new b3Transform(new b3Vec3(0, 0.5f + gap, 0), b3Quat_identity));
            assertEquals(1, manifold.pointCount, "capsule margin gap=" + gap);
            assertEquals(gap, manifold.points[0].separation, 1e-4f);
        }
    }

    @Test
    void slowlyApproachingRoundShapesDoNotRecycleAnEmptyContactIntoOverlap() {
        for (boolean capsule : new boolean[] { false, true }) {
            b3WorldDef definition = b3DefaultWorldDef();
            definition.gravity = new b3Vec3();
            b3WorldId world = b3CreateWorld(definition);
            try {
                b3BodyId target = b3CreateBody(world, b3DefaultBodyDef());
                b3ShapeDef shape = b3DefaultShapeDef();
                if (capsule) {
                    b3CreateCapsuleShape(target, shape,
                            new b3Capsule(new b3Vec3(-1, 0, 0), new b3Vec3(1, 0, 0), 0.5f));
                } else {
                    b3CreateSphereShape(target, shape, new b3Sphere(new b3Vec3(), 0.5f));
                }
                float dt = 1.0f / 60.0f;
                b3BodyDef bodyDefinition = b3DefaultBodyDef();
                bodyDefinition.type = b3_dynamicBody;
                bodyDefinition.position = new b3Pos(0, 0.75f + B3_LINEAR_SLOP(), 0);
                bodyDefinition.linearVelocity = new b3Vec3(0, -2 * B3_LINEAR_SLOP() / dt, 0);
                b3BodyId body = b3CreateBody(world, bodyDefinition);
                b3CreateSphereShape(body, shape, new b3Sphere(new b3Vec3(), 0.25f));
                for (int i = 0; i < 20; i++) {
                    b3World_Step(world, dt, 4);
                    assertTrue(b3Body_GetPosition(body).y - 0.75f > -B3_LINEAR_SLOP(),
                            "round target must retain a contact, capsule=" + capsule);
                }
            } finally {
                b3DestroyWorld(world);
            }
        }
    }

    @Test
    void preSolveRejectionInvalidatesTheEmptyCacheBeforeAcceptingAgain() {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.enableSleep = false;
        b3WorldId world = b3CreateWorld(definition);
        boolean[] reject = { true };
        b3World_SetPreSolveCallback(world,
                (b3ShapeId a, b3ShapeId b, b3Pos point, b3Vec3 normal, Object context) -> !reject[0], null);
        try {
            ground(world);
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            bodyDefinition.position = new b3Pos(0, 0.25f, 0);
            b3BodyId body = b3CreateBody(world, bodyDefinition);
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.enablePreSolveEvents = true;
            b3CreateSphereShape(body, shape, new b3Sphere(new b3Vec3(), 0.25f));
            b3World_Step(world, 1.0f / 60.0f, 4);
            reject[0] = false;
            for (int i = 0; i < 30; i++) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                assertTrue(b3Body_GetPosition(body).y - 0.25f > -B3_LINEAR_SLOP());
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void disablingSpeculativePointsAlsoDisablesContactRecycling() {
        assertTrue(countResting(true) > 0);
        assertEquals(0, countResting(false));
    }

    @Test
    void massChangesInvalidateContactsEvenWhenBodyOriginsDoNotMove() {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.enableSleep = false;
        b3WorldId world = b3CreateWorld(definition);
        try {
            ground(world);
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            bodyDefinition.position = new b3Pos(0, 0.5f, 0);
            b3BodyId body = b3CreateBody(world, bodyDefinition);
            b3ShapeId shape = b3CreateHullShape(body, b3DefaultShapeDef(),
                    b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            for (int i = 0; i < 10; i++) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            assertEquals(1, b3World_GetCounters(world).recycledContactCount);
            b3MassData mass = b3Body_GetMassData(body);
            mass.center.x = 0.1f;
            b3Body_SetMassData(body, mass);
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertEquals(0, b3World_GetCounters(world).recycledContactCount);
            b3Body_ApplyMassFromShapes(body);
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertEquals(0, b3World_GetCounters(world).recycledContactCount);
            b3Shape_SetDensity(shape, 2, true);
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertEquals(0, b3World_GetCounters(world).recycledContactCount);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void staticMassUpdatesRetainTheUnchangedContactCache() {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.enableSleep = false;
        b3WorldId world = b3CreateWorld(definition);
        try {
            b3ShapeId floor = ground(world);
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            bodyDefinition.position = new b3Pos(0, 0.5f, 0);
            b3BodyId body = b3CreateBody(world, bodyDefinition);
            b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            for (int i = 0; i < 10; i++) {
                b3World_Step(world, 1.0f / 60.0f, 4);
            }
            assertEquals(1, b3World_GetCounters(world).recycledContactCount);
            b3Body_ApplyMassFromShapes(b3Shape_GetBody(floor));
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertEquals(1, b3World_GetCounters(world).recycledContactCount);
            b3Shape_SetDensity(floor, 2, true);
            b3World_Step(world, 1.0f / 60.0f, 4);
            assertEquals(1, b3World_GetCounters(world).recycledContactCount);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static int countResting(boolean speculative) {
        b3WorldDef definition = b3DefaultWorldDef();
        definition.enableSleep = false;
        b3WorldId world = b3CreateWorld(definition);
        try {
            ground(world);
            b3BodyDef bodyDefinition = b3DefaultBodyDef();
            bodyDefinition.type = b3_dynamicBody;
            bodyDefinition.position = new b3Pos(0, 0.5f, 0);
            b3BodyId body = b3CreateBody(world, bodyDefinition);
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.enableSpeculativeContact = speculative;
            b3CreateHullShape(body, shape, b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            int recycled = 0;
            for (int i = 0; i < 60; i++) {
                b3World_Step(world, 1.0f / 60.0f, 4);
                recycled += b3World_GetCounters(world).recycledContactCount;
            }
            return recycled;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static b3ShapeId ground(b3WorldId world) {
        b3BodyDef definition = b3DefaultBodyDef();
        definition.position = new b3Pos(0, -0.5f, 0);
        b3BodyId ground = b3CreateBody(world, definition);
        return b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(10, 0.5f, 10).base);
    }
}
