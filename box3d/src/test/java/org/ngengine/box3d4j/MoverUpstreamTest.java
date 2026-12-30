package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CollideMoverAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndHull;
import static org.ngengine.box3d4j.B3.b3CollideMoverAndSphere;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3IsNormalized;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3SolvePlanes;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of the enabled cases in upstream test_mover.c.
 */
final class MoverUpstreamTest {
    @Test
    void allUpstreamPlaneAndMoverCasesPass() {
        parallelPlanes();
        gamePlanes();
        moverSphereSeparated();
        moverSphereTouching();
        moverSphereDeepOverlap();
        moverCapsuleSeparated();
        moverCapsuleTouching();
        moverCapsuleDeepOverlap();
        moverCapsuleParallelOverlap();
        moverHullSeparated();
        moverHullTouching();
        moverHullDeepOverlap();
    }

    private static void parallelPlanes() {
        b3CollisionPlane[] planes = { new b3CollisionPlane(), new b3CollisionPlane() };
        planes[0].plane.normal = new b3Vec3(0.0f, 0.0f, 1.0f);
        planes[0].plane.offset = 0.5f;
        planes[0].pushLimit = Float.MAX_VALUE;
        planes[1].plane.normal = new b3Vec3(0.0f, 0.0f, 1.0f);
        planes[1].plane.offset = 1.0f;
        planes[1].pushLimit = Float.MAX_VALUE;
        b3PlaneSolverResult result = b3SolvePlanes(new b3Vec3(), planes, 2);
        assertEquals(2, result.iterationCount);
        assertEquals(1.0f, result.delta.z, 0.0055f);
    }

    private static void gamePlanes() {
        b3CollisionPlane[] planes = { new b3CollisionPlane(), new b3CollisionPlane() };
        planes[0].plane.normal = new b3Vec3(0.0f, -0.23941046f, 0.970918416f);
        planes[0].plane.offset = 0.390724182f;
        planes[0].pushLimit = Float.MAX_VALUE;
        planes[1].plane.normal = new b3Vec3(0.0f, 0.0f, 1.0f);
        planes[1].plane.offset = 1.49998093f;
        planes[1].pushLimit = Float.MAX_VALUE;
        b3Vec3 target = new b3Vec3(-2.5390625f, 0.0f, -73.6880798f);
        planes[0].plane.offset -= b3Dot(planes[0].plane.normal, target);
        planes[1].plane.offset -= b3Dot(planes[1].plane.normal, target);
        b3PlaneSolverResult result = b3SolvePlanes(new b3Vec3(), planes, 2);
        assertEquals(20, result.iterationCount);
    }

    private static void moverSphereSeparated() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(0, b3CollideMoverAndSphere(result,
                new b3Sphere(new b3Vec3(), 0.5f),
                new b3Capsule(new b3Vec3(4.0f, 3.0f, 0.0f), new b3Vec3(6.0f, 3.0f, 0.0f), 0.2f)));
    }

    private static void moverSphereTouching() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(1, b3CollideMoverAndSphere(result,
                new b3Sphere(new b3Vec3(), 0.5f),
                new b3Capsule(new b3Vec3(-1.0f, 0.6f, 0.0f), new b3Vec3(1.0f, 0.6f, 0.0f), 0.2f)));
        assertTrue(b3IsNormalized(result.plane.normal));
        assertTrue(result.plane.normal.y > 0.99f);
        assertEquals(0.1f, result.plane.offset, 1.0e-5f);
    }

    private static void moverSphereDeepOverlap() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(1, b3CollideMoverAndSphere(result,
                new b3Sphere(new b3Vec3(), 0.5f),
                new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f), 0.2f)));
        assertTrue(b3IsNormalized(result.plane.normal));
        assertEquals(0.0f, result.plane.normal.x, 1.0e-5f);
        assertEquals(0.7f, result.plane.offset, 1.0e-5f);
    }

    private static void moverCapsuleSeparated() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(0, b3CollideMoverAndCapsule(result,
                new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f), 0.3f),
                new b3Capsule(new b3Vec3(-1.0f, 5.0f, 0.0f), new b3Vec3(1.0f, 5.0f, 0.0f), 0.2f)));
    }

    private static void moverCapsuleTouching() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(1, b3CollideMoverAndCapsule(result,
                new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f), 0.3f),
                new b3Capsule(new b3Vec3(-1.0f, 0.4f, 0.0f), new b3Vec3(1.0f, 0.4f, 0.0f), 0.2f)));
        assertTrue(b3IsNormalized(result.plane.normal));
        assertTrue(result.plane.normal.y > 0.99f);
        assertEquals(0.1f, result.plane.offset, 1.0e-5f);
    }

    private static void moverCapsuleDeepOverlap() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(1, b3CollideMoverAndCapsule(result,
                new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f), 0.3f),
                new b3Capsule(new b3Vec3(0.0f, 0.0f, -1.0f), new b3Vec3(0.0f, 0.0f, 1.0f), 0.2f)));
        assertTrue(b3IsNormalized(result.plane.normal));
        assertEquals(0.0f, result.plane.normal.x, 1.0e-5f);
        assertEquals(0.0f, result.plane.normal.z, 1.0e-5f);
        assertEquals(0.5f, result.plane.offset, 1.0e-5f);
    }

    private static void moverCapsuleParallelOverlap() {
        b3PlaneResult result = new b3PlaneResult();
        b3Capsule capsule = new b3Capsule(
                new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f), 0.3f);
        assertEquals(1, b3CollideMoverAndCapsule(result, capsule,
                new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f), 0.2f)));
        assertTrue(b3IsNormalized(result.plane.normal));
        assertEquals(0.0f, result.plane.normal.x, 1.0e-5f);
        assertEquals(0.5f, result.plane.offset, 1.0e-5f);
    }

    private static void moverHullSeparated() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(0, b3CollideMoverAndHull(result, b3MakeBoxHull(0.5f, 0.5f, 0.5f).base,
                new b3Capsule(new b3Vec3(-0.3f, 5.0f, 0.0f), new b3Vec3(0.3f, 5.0f, 0.0f), 0.2f)));
    }

    private static void moverHullTouching() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(1, b3CollideMoverAndHull(result, b3MakeBoxHull(0.5f, 0.5f, 0.5f).base,
                new b3Capsule(new b3Vec3(-0.3f, 0.6f, 0.0f), new b3Vec3(0.3f, 0.6f, 0.0f), 0.2f)));
        assertTrue(b3IsNormalized(result.plane.normal));
        assertTrue(result.plane.normal.y > 0.99f);
        assertEquals(0.1f, result.plane.offset, 1.0e-4f);
    }

    private static void moverHullDeepOverlap() {
        b3PlaneResult result = new b3PlaneResult();
        assertEquals(0, b3CollideMoverAndHull(result, b3MakeBoxHull(0.5f, 0.5f, 0.5f).base,
                new b3Capsule(new b3Vec3(-0.2f, 0.0f, 0.0f), new b3Vec3(0.2f, 0.0f, 0.0f), 0.1f)));
    }
}
