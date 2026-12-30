package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Floating and drag stability scenarios from Box3D's shape tests.
 */
final class BuoyancyTest {
    private static final float TIME_STEP = 1.0f / 60.0f;

    @Test
    void shapeBuoyancyRightingTest() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3Capsule log = new b3Capsule(new b3Vec3(-1, 0, 0), new b3Vec3(1, 0, 0), 0.25f);
            b3BoxHull plate = b3MakeBoxHull(1, 0.1f, 0.6f);
            b3Vec3[] axes = {new b3Vec3(1, 2, 0.5f), new b3Vec3(-0.3f, 0.2f, 1),
                    b3Vec3_axisY, new b3Vec3(1, -1, 1)};
            float[] angles = {1.2f, 0.9f, 2.0f, 2.5f};
            b3BodyId[] bodies = new b3BodyId[2 * angles.length];
            b3ShapeId[] shapes = new b3ShapeId[bodies.length];
            for (int i = 0; i < angles.length; i++) {
                b3BodyDef def = b3DefaultBodyDef();
                def.type = b3_dynamicBody;
                def.enableSleep = false;
                def.rotation = b3MakeQuatFromAxisAngle(b3Normalize(axes[i]), angles[i]);
                def.position = new b3Pos(4 * i, 1, 0);
                bodies[2 * i] = b3CreateBody(world, def);
                def.position = new b3Pos(4 * i, 1, 4);
                bodies[2 * i + 1] = b3CreateBody(world, def);

                b3ShapeDef shape = b3DefaultShapeDef();
                shape.density = 1.0f;
                shapes[2 * i] = b3CreateCapsuleShape(bodies[2 * i], shape, log);
                shape.density = 0.6f;
                shapes[2 * i + 1] = b3CreateHullShape(bodies[2 * i + 1], shape, plate.base);
            }

            b3Pos surface = new b3Pos();
            b3Vec3 current = new b3Vec3();
            for (int step = 0; step < 1200; step++) {
                for (b3ShapeId shape : shapes) {
                    b3Shape_ApplyBuoyancy(shape, b3Vec3_axisY, surface, 2, current, 1, 1, true);
                }
                b3World_Step(world, TIME_STEP, 4);
            }

            for (int i = 0; i < angles.length; i++) {
                b3Vec3 axis = b3RotateVector(b3Body_GetRotation(bodies[2 * i]), b3Vec3_axisX);
                b3Vec3 normal = b3RotateVector(b3Body_GetRotation(bodies[2 * i + 1]), b3Vec3_axisY);
                assertEquals(0.0f, b3Dot(axis, b3Vec3_axisY), 0.02f);
                assertTrue(Math.abs(b3Dot(normal, b3Vec3_axisY)) > 0.999f);
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void shapeBuoyancyDragStabilityTest() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            def.linearVelocity = new b3Vec3(5, 0, 0);
            def.angularVelocity = new b3Vec3(0, 6, 8);
            def.linearDamping = 0;
            def.angularDamping = 0;
            b3BodyId body = b3CreateBody(world, def);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 0.01f;
            b3ShapeId shape = b3CreateHullShape(body, shapeDef, b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            b3World_Step(world, TIME_STEP, 1);

            b3Pos surface = new b3Pos(0, 10, 0);
            b3Vec3 current = new b3Vec3();
            for (int step = 0; step < 120; step++) {
                b3Shape_ApplyBuoyancy(shape, b3Vec3_axisY, surface, 2, current, 5, 5, true);
                b3World_Step(world, TIME_STEP, 1);
                assertTrue(b3Length(b3Body_GetLinearVelocity(body)) <= 5.0f);
                assertTrue(b3Length(b3Body_GetAngularVelocity(body)) <= 10.0f);
            }
            assertEquals(0.0f, b3Length(b3Body_GetLinearVelocity(body)), 0.001f);
            assertEquals(0.0f, b3Length(b3Body_GetAngularVelocity(body)), 0.001f);
        } finally {
            b3DestroyWorld(world);
        }
    }
}
