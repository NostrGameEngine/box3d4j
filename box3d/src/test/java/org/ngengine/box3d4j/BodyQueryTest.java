package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_CastRay;
import static org.ngengine.box3d4j.B3.b3Body_CastShape;
import static org.ngengine.box3d4j.B3.b3Body_CollideMover;
import static org.ngengine.box3d4j.B3.b3Body_OverlapShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Explicit-transform body queries translated from upstream test_body_query.c.
 */
final class BodyQueryTest {
    @Test
    void rayCastUsesTheSuppliedTransformForRotationAndFarOrigins() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3ShapeId nearId = b3CreateSphereShape(body, shapeDef,
                    new b3Sphere(b3Vec3_zero, 1.0f));
            b3CreateSphereShape(body, shapeDef,
                    new b3Sphere(new b3Vec3(4, 0, 0), 1.0f));

            b3Pos origin = new b3Pos(1.0e6f, -2.0e6f, 5.0e5f);
            b3WorldTransform farTransform = new b3WorldTransform(
                    b3OffsetPos(origin, new b3Vec3(5, 0, 0)), b3Quat_identity);
            b3BodyCastResult far = b3Body_CastRay(body, origin,
                    new b3Vec3(10, 0, 0), b3DefaultQueryFilter(), 1.0f, farTransform);
            assertTrue(far.hit);
            assertEquals(nearId.index1, far.shapeId.index1);
            assertEquals(nearId.generation, far.shapeId.generation);
            assertEquals(0.4f, far.fraction, 1e-5f);
            assertVec(new b3Vec3(-1, 0, 0), far.normal, 1e-5f);

            b3BodyId rotatedBody = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateSphereShape(rotatedBody, shapeDef,
                    new b3Sphere(new b3Vec3(0, 2, 0), 0.5f));
            b3WorldTransform rotatedTransform = new b3WorldTransform(new b3Pos(),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI));
            b3BodyCastResult rotated = b3Body_CastRay(rotatedBody, new b3Pos(),
                    new b3Vec3(-4, 0, 0), b3DefaultQueryFilter(), 1.0f, rotatedTransform);
            assertTrue(rotated.hit);
            assertEquals(0.375f, rotated.fraction, 1e-5f);
            assertVec(new b3Vec3(1, 0, 0), rotated.normal, 1e-5f);
            assertEquals(-1.5f, rotated.point.x, 1e-4f);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void shapeCastPreservesExplicitTransformFramingNearAndFar() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateHullShape(body, b3DefaultShapeDef(),
                    b3MakeBoxHull(1, 1, 1).base);
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.5f);
            b3WorldTransform nearTransform = new b3WorldTransform(new b3Pos(5, 0, 0),
                    b3Quat_identity);
            b3BodyCastResult near = b3Body_CastShape(body, new b3Pos(), proxy,
                    new b3Vec3(10, 0, 0), b3DefaultQueryFilter(), 1.0f, false,
                    nearTransform);
            assertShapeHit(near);

            b3Pos origin = new b3Pos(1.0e6f, -2.0e6f, 5.0e5f);
            b3WorldTransform farTransform = new b3WorldTransform(
                    b3OffsetPos(origin, new b3Vec3(5, 0, 0)), b3Quat_identity);
            b3BodyCastResult far = b3Body_CastShape(body, origin, proxy,
                    new b3Vec3(10, 0, 0), b3DefaultQueryFilter(), 1.0f, false,
                    farTransform);
            assertShapeHit(far);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void overlapUsesTheSuppliedTransformAndQueryFilter() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateHullShape(body, b3DefaultShapeDef(),
                    b3MakeBoxHull(1, 1, 1).base);
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.5f);
            b3QueryFilter filter = b3DefaultQueryFilter();
            assertTrue(b3Body_OverlapShape(body, new b3Pos(), proxy, filter,
                    new b3WorldTransform(new b3Pos(), b3Quat_identity)));
            assertFalse(b3Body_OverlapShape(body, new b3Pos(), proxy, filter,
                    new b3WorldTransform(new b3Pos(20, 0, 0), b3Quat_identity)));
            filter.maskBits = 0;
            assertFalse(b3Body_OverlapShape(body, new b3Pos(), proxy, filter,
                    new b3WorldTransform(new b3Pos(), b3Quat_identity)));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void collideMoverRotatesPlanesAndHonorsCapacity() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyId boxBody = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateHullShape(boxBody, b3DefaultShapeDef(),
                    b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            b3Capsule rotatedMover = new b3Capsule(new b3Vec3(-0.3f, 0, 0.6f),
                    new b3Vec3(0.3f, 0, 0.6f), 0.2f);
            b3BodyPlaneResult[] planes = new b3BodyPlaneResult[4];
            b3WorldTransform rotated = new b3WorldTransform(new b3Pos(),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.5f * B3_PI));
            int count = b3Body_CollideMover(boxBody, planes, planes.length,
                    new b3Pos(), rotatedMover, b3DefaultQueryFilter(), rotated);
            assertEquals(1, count);
            assertTrue(planes[0].result.plane.normal.z > 0.99f);
            assertEquals(0.1f, planes[0].result.plane.offset, 1e-4f);

            b3BodyId sphereBody = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateSphereShape(sphereBody, shapeDef,
                    new b3Sphere(new b3Vec3(-0.4f, 0.6f, 0), 0.5f));
            b3CreateSphereShape(sphereBody, shapeDef,
                    new b3Sphere(new b3Vec3(0.4f, 0.6f, 0), 0.5f));
            b3Capsule mover = new b3Capsule(new b3Vec3(-1, 0, 0),
                    new b3Vec3(1, 0, 0), 0.2f);
            b3WorldTransform identity = new b3WorldTransform(new b3Pos(), b3Quat_identity);
            assertEquals(1, b3Body_CollideMover(sphereBody, planes, 1,
                    new b3Pos(), mover, b3DefaultQueryFilter(), identity));
            assertEquals(2, b3Body_CollideMover(sphereBody, planes, planes.length,
                    new b3Pos(), mover, b3DefaultQueryFilter(), identity));
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void assertShapeHit(b3BodyCastResult result) {
        assertTrue(result.hit);
        assertEquals(0.35f, result.fraction, 1e-2f);
        assertEquals(-1.0f, result.normal.x, 1e-4f);
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }
}
