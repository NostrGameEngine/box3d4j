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
import static org.ngengine.box3d4j.B3.b3IsNormalized;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of every enabled subtest in the pinned upstream test_body_query.c.
 */
final class BodyQueryUpstreamTest {
    @Test
    void castRayHitsSphere() {
        try (QueryWorld fixture = new QueryWorld()) {
            b3ShapeId shapeId = b3CreateSphereShape(fixture.bodyId, b3DefaultShapeDef(),
                    new b3Sphere(b3Vec3_zero, 1.0f));

            b3BodyCastResult result = b3Body_CastRay(fixture.bodyId, new b3Pos(),
                    new b3Vec3(10, 0, 0), b3DefaultQueryFilter(), 1.0f,
                    identityAt(5, 0, 0));

            assertTrue(result.hit);
            assertTrue(b3Shape_IsValid(result.shapeId));
            assertEquals(shapeId.index1, result.shapeId.index1);
            assertEquals(0.4f, result.fraction, 1e-5f);
            assertVec(new b3Vec3(-1, 0, 0), result.normal, 1e-5f);
            assertPos(new b3Pos(4, 0, 0), result.point, 1e-4f);
        }
    }

    @Test
    void castRayMiss() {
        try (QueryWorld fixture = new QueryWorld()) {
            b3CreateSphereShape(fixture.bodyId, b3DefaultShapeDef(),
                    new b3Sphere(b3Vec3_zero, 1.0f));
            b3BodyCastResult result = b3Body_CastRay(fixture.bodyId, new b3Pos(),
                    new b3Vec3(0, 10, 0), b3DefaultQueryFilter(), 1.0f,
                    identityAt(5, 0, 0));
            assertFalse(result.hit);
        }
    }

    @Test
    void castRayClosestShape() {
        try (QueryWorld fixture = new QueryWorld()) {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3ShapeId nearId = b3CreateSphereShape(fixture.bodyId, shapeDef,
                    new b3Sphere(b3Vec3_zero, 1.0f));
            b3CreateSphereShape(fixture.bodyId, shapeDef,
                    new b3Sphere(new b3Vec3(4, 0, 0), 1.0f));

            b3BodyCastResult result = b3Body_CastRay(fixture.bodyId,
                    new b3Pos(-5, 0, 0), new b3Vec3(10, 0, 0),
                    b3DefaultQueryFilter(), 1.0f, identityAt(0, 0, 0));

            assertTrue(result.hit);
            assertEquals(nearId.index1, result.shapeId.index1);
            assertEquals(nearId.generation, result.shapeId.generation);
            assertEquals(0.4f, result.fraction, 1e-5f);
        }
    }

    @Test
    void castRayRotatedBody() {
        try (QueryWorld fixture = new QueryWorld()) {
            b3CreateSphereShape(fixture.bodyId, b3DefaultShapeDef(),
                    new b3Sphere(new b3Vec3(0, 2, 0), 0.5f));
            b3WorldTransform bodyTransform = new b3WorldTransform(new b3Pos(),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI));

            b3BodyCastResult result = b3Body_CastRay(fixture.bodyId, new b3Pos(),
                    new b3Vec3(-4, 0, 0), b3DefaultQueryFilter(), 1.0f, bodyTransform);

            assertTrue(result.hit);
            assertEquals(0.375f, result.fraction, 1e-5f);
            assertEquals(1.0f, result.normal.x, 1e-5f);
            assertEquals(-1.5f, result.point.x, 1e-4f);
        }
    }

    @Test
    void castRayFarFromOrigin() {
        try (QueryWorld fixture = new QueryWorld()) {
            b3CreateSphereShape(fixture.bodyId, b3DefaultShapeDef(),
                    new b3Sphere(b3Vec3_zero, 1.0f));
            b3Pos origin = new b3Pos(1.0e6f, -2.0e6f, 5.0e5f);
            b3WorldTransform bodyTransform = new b3WorldTransform(
                    b3OffsetPos(origin, new b3Vec3(5, 0, 0)), b3Quat_identity);

            b3BodyCastResult result = b3Body_CastRay(fixture.bodyId, origin,
                    new b3Vec3(10, 0, 0), b3DefaultQueryFilter(), 1.0f, bodyTransform);

            assertTrue(result.hit);
            assertEquals(0.4f, result.fraction, 1e-5f);
            assertVec(new b3Vec3(-1, 0, 0), result.normal, 1e-5f);
        }
    }

    @Test
    void castShapeHitsBox() {
        try (QueryWorld fixture = queryWorldWithBox(1.0f)) {
            b3BodyCastResult result = b3Body_CastShape(fixture.bodyId, new b3Pos(),
                    pointProxy(), new b3Vec3(10, 0, 0), b3DefaultQueryFilter(), 1.0f,
                    false, identityAt(5, 0, 0));

            assertTrue(result.hit);
            assertTrue(b3Shape_IsValid(result.shapeId));
            assertEquals(0.35f, result.fraction, 1e-2f);
            assertEquals(-1.0f, result.normal.x, 1e-4f);
            assertEquals(4.0f, result.point.x, 1e-3f);
        }
    }

    @Test
    void castShapeMiss() {
        try (QueryWorld fixture = queryWorldWithBox(1.0f)) {
            b3BodyCastResult result = b3Body_CastShape(fixture.bodyId, new b3Pos(),
                    pointProxy(), new b3Vec3(0, 10, 0), b3DefaultQueryFilter(), 1.0f,
                    false, identityAt(5, 0, 0));
            assertFalse(result.hit);
        }
    }

    @Test
    void castShapeRotatedBody() {
        try (QueryWorld fixture = new QueryWorld()) {
            b3CreateSphereShape(fixture.bodyId, b3DefaultShapeDef(),
                    new b3Sphere(new b3Vec3(0, 2, 0), 1.0f));
            b3WorldTransform bodyTransform = new b3WorldTransform(new b3Pos(),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI));

            b3BodyCastResult result = b3Body_CastShape(fixture.bodyId, new b3Pos(),
                    pointProxy(), new b3Vec3(-4, 0, 0), b3DefaultQueryFilter(), 1.0f,
                    false, bodyTransform);

            assertTrue(result.hit);
            assertEquals(0.125f, result.fraction, 1e-2f);
            assertEquals(1.0f, result.normal.x, 1e-4f);
            assertEquals(-1.0f, result.point.x, 1e-3f);
        }
    }

    @Test
    void castShapeFarFromOrigin() {
        try (QueryWorld fixture = queryWorldWithBox(1.0f)) {
            b3Pos origin = new b3Pos(1.0e6f, -2.0e6f, 5.0e5f);
            b3WorldTransform bodyTransform = new b3WorldTransform(
                    b3OffsetPos(origin, new b3Vec3(5, 0, 0)), b3Quat_identity);

            b3BodyCastResult result = b3Body_CastShape(fixture.bodyId, origin,
                    pointProxy(), new b3Vec3(10, 0, 0), b3DefaultQueryFilter(), 1.0f,
                    false, bodyTransform);

            assertTrue(result.hit);
            assertEquals(0.35f, result.fraction, 1e-2f);
            assertEquals(-1.0f, result.normal.x, 1e-4f);
        }
    }

    @Test
    void overlapTrue() {
        try (QueryWorld fixture = queryWorldWithBox(1.0f)) {
            assertTrue(b3Body_OverlapShape(fixture.bodyId, new b3Pos(5, 0, 0),
                    pointProxy(), b3DefaultQueryFilter(), identityAt(5, 0, 0)));
        }
    }

    @Test
    void overlapFalse() {
        try (QueryWorld fixture = queryWorldWithBox(1.0f)) {
            assertFalse(b3Body_OverlapShape(fixture.bodyId, new b3Pos(20, 0, 0),
                    pointProxy(), b3DefaultQueryFilter(), identityAt(5, 0, 0)));
        }
    }

    @Test
    void overlapRespectsBodyTransform() {
        try (QueryWorld fixture = queryWorldWithBox(1.0f)) {
            b3ShapeProxy proxy = pointProxy();
            b3Pos origin = new b3Pos();
            assertTrue(b3Body_OverlapShape(fixture.bodyId, origin, proxy,
                    b3DefaultQueryFilter(), identityAt(0, 0, 0)));
            assertFalse(b3Body_OverlapShape(fixture.bodyId, origin, proxy,
                    b3DefaultQueryFilter(), identityAt(20, 0, 0)));
        }
    }

    @Test
    void overlapFilter() {
        try (QueryWorld fixture = queryWorldWithBox(1.0f)) {
            b3QueryFilter filter = b3DefaultQueryFilter();
            filter.maskBits = 0;
            assertFalse(b3Body_OverlapShape(fixture.bodyId, new b3Pos(), pointProxy(),
                    filter, identityAt(0, 0, 0)));
        }
    }

    @Test
    void moverTouchesBox() {
        try (QueryWorld fixture = queryWorldWithBox(0.5f)) {
            b3Capsule mover = new b3Capsule(new b3Vec3(-0.3f, 0.6f, 0),
                    new b3Vec3(0.3f, 0.6f, 0), 0.2f);
            b3BodyPlaneResult[] planes = new b3BodyPlaneResult[4];
            int count = b3Body_CollideMover(fixture.bodyId, planes, planes.length,
                    new b3Pos(), mover, b3DefaultQueryFilter(), identityAt(0, 0, 0));

            assertEquals(1, count);
            assertTrue(b3Shape_IsValid(planes[0].shapeId));
            assertTrue(b3IsNormalized(planes[0].result.plane.normal));
            assertTrue(planes[0].result.plane.normal.y > 0.99f);
            assertEquals(0.1f, planes[0].result.plane.offset, 1e-4f);
        }
    }

    @Test
    void moverSeparated() {
        try (QueryWorld fixture = queryWorldWithBox(0.5f)) {
            b3Capsule mover = new b3Capsule(new b3Vec3(-0.3f, 5, 0),
                    new b3Vec3(0.3f, 5, 0), 0.2f);
            b3BodyPlaneResult[] planes = new b3BodyPlaneResult[4];
            assertEquals(0, b3Body_CollideMover(fixture.bodyId, planes, planes.length,
                    new b3Pos(), mover, b3DefaultQueryFilter(), identityAt(0, 0, 0)));
        }
    }

    @Test
    void moverRotatedBody() {
        try (QueryWorld fixture = queryWorldWithBox(0.5f)) {
            b3Capsule mover = new b3Capsule(new b3Vec3(-0.3f, 0, 0.6f),
                    new b3Vec3(0.3f, 0, 0.6f), 0.2f);
            b3BodyPlaneResult[] planes = new b3BodyPlaneResult[4];
            b3WorldTransform bodyTransform = new b3WorldTransform(new b3Pos(),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.5f * B3_PI));
            int count = b3Body_CollideMover(fixture.bodyId, planes, planes.length,
                    new b3Pos(), mover, b3DefaultQueryFilter(), bodyTransform);

            assertEquals(1, count);
            assertTrue(b3IsNormalized(planes[0].result.plane.normal));
            assertTrue(planes[0].result.plane.normal.z > 0.99f);
            assertEquals(0.1f, planes[0].result.plane.offset, 1e-4f);
        }
    }

    @Test
    void moverCapacity() {
        try (QueryWorld fixture = new QueryWorld()) {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateSphereShape(fixture.bodyId, shapeDef,
                    new b3Sphere(new b3Vec3(-0.4f, 0.6f, 0), 0.5f));
            b3CreateSphereShape(fixture.bodyId, shapeDef,
                    new b3Sphere(new b3Vec3(0.4f, 0.6f, 0), 0.5f));
            b3Capsule mover = new b3Capsule(new b3Vec3(-1, 0, 0),
                    new b3Vec3(1, 0, 0), 0.2f);
            b3BodyPlaneResult[] planes = new b3BodyPlaneResult[4];

            assertEquals(1, b3Body_CollideMover(fixture.bodyId, planes, 1,
                    new b3Pos(), mover, b3DefaultQueryFilter(), identityAt(0, 0, 0)));
            assertEquals(2, b3Body_CollideMover(fixture.bodyId, planes, planes.length,
                    new b3Pos(), mover, b3DefaultQueryFilter(), identityAt(0, 0, 0)));
        }
    }

    private static QueryWorld queryWorldWithBox(float halfExtent) {
        QueryWorld fixture = new QueryWorld();
        b3CreateHullShape(fixture.bodyId, b3DefaultShapeDef(),
                b3MakeBoxHull(halfExtent, halfExtent, halfExtent).base);
        return fixture;
    }

    private static b3ShapeProxy pointProxy() {
        return new b3ShapeProxy(new b3Vec3[] { new b3Vec3() }, 1, 0.5f);
    }

    private static b3WorldTransform identityAt(float x, float y, float z) {
        return new b3WorldTransform(new b3Pos(x, y, z), b3Quat_identity);
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }

    private static void assertPos(b3Pos expected, b3Pos actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }

    private static final class QueryWorld implements AutoCloseable {
        final b3WorldId worldId;
        final b3BodyId bodyId;

        QueryWorld() {
            worldId = b3CreateWorld(b3DefaultWorldDef());
            bodyId = b3CreateBody(worldId, b3DefaultBodyDef());
        }

        @Override
        public void close() {
            b3DestroyWorld(worldId);
        }
    }
}
