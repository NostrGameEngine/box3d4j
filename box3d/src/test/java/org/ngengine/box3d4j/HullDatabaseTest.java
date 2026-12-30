package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateTransformedHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyShape;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Shape_GetHull;
import static org.ngengine.box3d4j.B3.b3Shape_SetHull;
import static org.ngengine.box3d4j.B3.b3Shape_SetSphere;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;

import org.junit.jupiter.api.Test;

/**
 * Direct port of the shared-hull database regression in upstream test_world.c.
 */
final class HullDatabaseTest {
    @Test
    void identicalHullDataIsSharedAndReferenceCountedPerWorld() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3ShapeDef shapeDef = b3DefaultShapeDef();

            b3BodyId bodyA = b3CreateBody(world, bodyDef);
            b3BodyId bodyB = b3CreateBody(world, bodyDef);
            b3ShapeId shapeA = b3CreateHullShape(bodyA, shapeDef, box.base);
            b3ShapeId shapeB = b3CreateHullShape(bodyB, shapeDef, box.base);

            b3HullData gotA = b3Shape_GetHull(shapeA);
            b3HullData gotB = b3Shape_GetHull(shapeB);
            assertSame(gotA, gotB);
            assertNotSame(box.base, gotA);
            assertEquals(1, B3WorldPort.getHullDatabaseSizeForTest(world));

            b3BoxHull independentBox = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
            b3BodyId bodyC = b3CreateBody(world, bodyDef);
            b3ShapeId shapeC = b3CreateHullShape(bodyC, shapeDef, independentBox.base);
            assertSame(gotA, b3Shape_GetHull(shapeC));
            assertEquals(1, B3WorldPort.getHullDatabaseSizeForTest(world));
            b3DestroyShape(shapeC, true);

            b3BoxHull otherBox = b3MakeBoxHull(0.3f, 0.3f, 0.3f);
            b3BodyId bodyD = b3CreateBody(world, bodyDef);
            b3ShapeId shapeD = b3CreateHullShape(bodyD, shapeDef, otherBox.base);
            b3HullData gotD = b3Shape_GetHull(shapeD);
            assertEquals(2, B3WorldPort.getHullDatabaseSizeForTest(world));
            b3Shape_SetHull(shapeD, gotD);
            assertSame(gotD, b3Shape_GetHull(shapeD));
            assertEquals(2, B3WorldPort.getHullDatabaseSizeForTest(world));
            b3DestroyShape(shapeD, true);

            b3DestroyShape(shapeA, true);
            assertSame(gotB, b3Shape_GetHull(shapeB));
            assertEquals(1, B3WorldPort.getHullDatabaseSizeForTest(world));
            b3DestroyShape(shapeB, true);
            assertEquals(0, B3WorldPort.getHullDatabaseSizeForTest(world));

            b3BodyId bodyE = b3CreateBody(world, bodyDef);
            b3ShapeId shapeE = b3CreateHullShape(bodyE, shapeDef, box.base);
            assertEquals(1, B3WorldPort.getHullDatabaseSizeForTest(world));
            b3Shape_SetSphere(shapeE, new b3Sphere(new b3Vec3(), 0.25f));
            assertEquals(0, B3WorldPort.getHullDatabaseSizeForTest(world));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void identicalTransformedHullsShareTheOwnedBakedCopy() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3HullData source = b3MakeBoxHull(0.5f, 0.75f, 1.0f).base;
            b3Transform transform = new b3Transform(
                    new b3Vec3(1.0f, 2.0f, 3.0f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.4f));
            b3Vec3 scale = new b3Vec3(2.0f, 0.5f, 1.5f);
            b3BodyId bodyA = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyId bodyB = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeId shapeA = b3CreateTransformedHullShape(
                    bodyA, b3DefaultShapeDef(), source, transform, scale);
            b3ShapeId shapeB = b3CreateTransformedHullShape(
                    bodyB, b3DefaultShapeDef(), source, transform, scale);

            assertSame(b3Shape_GetHull(shapeA), b3Shape_GetHull(shapeB));
            assertEquals(1, B3WorldPort.getHullDatabaseSizeForTest(world));
        } finally {
            b3DestroyWorld(world);
        }
    }
}
