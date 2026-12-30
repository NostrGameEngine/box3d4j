package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CollideCapsuleAndTriangle;
import static org.ngengine.box3d4j.B3.b3CollideHullAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideHullAndSphere;
import static org.ngengine.box3d4j.B3.b3CollideHullAndTriangle;
import static org.ngengine.box3d4j.B3.b3CollideHulls;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3LineDistance;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3_edgePairAxis;
import static org.ngengine.box3d4j.B3.b3_faceAxisA;
import static org.ngengine.box3d4j.B3.b3_faceAxisB;
import static org.ngengine.box3d4j.B3.b3_featureEdge1;
import static org.ngengine.box3d4j.B3.b3_featureEdge3;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;
import static org.ngengine.box3d4j.B3.b3_manualEdgePairAxis;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * One-to-one executable port of current upstream {@code test/test_manifold.c}.
 */
final class ManifoldUpstreamTest {
    private static final float ROOT_2 = 1.41421356f;
    private static final float HALF_ROOT_2 = 0.70710678f;
    private static final float HALF_DIAGONAL = 0.87f;
    private static final b3Vec3 AXIS_X = new b3Vec3(1, 0, 0);
    private static final b3Vec3 AXIS_Y = new b3Vec3(0, 1, 0);
    private static final b3Vec3 AXIS_Z = new b3Vec3(0, 0, 1);
    private static final b3Vec3[] TILT_AXES = {
            new b3Vec3(0.57735027f, 0.57735027f, 0.57735027f),
            new b3Vec3(0.70710678f, 0.0f, 0.70710678f),
            new b3Vec3(0.26726124f, 0.53452248f, 0.80178373f),
            new b3Vec3(-0.48507125f, 0.72760688f, -0.48507125f)
    };
    private static final float[] TILT_ANGLES = {
            0.0f, 1e-7f, 1e-6f, 1e-5f, 1e-4f, 1e-3f, 0.004f, 0.005f, 0.006f, 0.01f, 0.05f
    };
    private int seed = 12345;

    private static b3Quat exactQuat(b3Vec3 axis, float radians) {
        float half = 0.5f * radians;
        float sine = (float) Math.sin(half);
        return new b3Quat(sine * axis.x, sine * axis.y, sine * axis.z, (float) Math.cos(half));
    }

    private static b3Transform exactRotation(b3Vec3 axis, float radians) {
        return new b3Transform(new b3Vec3(), exactQuat(axis, radians));
    }

    private static b3BoxHull[] crossedEdgeHulls(float halfWidth) {
        return new b3BoxHull[] {
                b3MakeTransformedBoxHull(halfWidth, halfWidth, halfWidth,
                        exactRotation(AXIS_Y, 0.25f * B3_PI)),
                b3MakeTransformedBoxHull(halfWidth, halfWidth, halfWidth,
                        exactRotation(AXIS_Z, 0.25f * B3_PI))
        };
    }

    private static b3Transform slideX(float x) {
        return new b3Transform(new b3Vec3(x, 0, 0), b3Quat_identity);
    }

    private static float minSeparation(b3LocalManifold manifold) {
        float result = Float.MAX_VALUE;
        for (int i = 0; i < manifold.pointCount; ++i) {
            result = b3MinFloat(result, manifold.points[i].separation);
        }
        return result;
    }

    @Test
    void crossedEdgeTest() {
        b3BoxHull[] hulls = crossedEdgeHulls(0.5f);
        for (float distance : new float[] { 1.42f, ROOT_2, 1.41f, 1.3f }) {
            float expected = distance - ROOT_2;
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3SATCache cache = new b3SATCache();
            b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, slideX(distance), cache);
            assertEquals(1, manifold.pointCount);
            assertEquals(b3_edgePairAxis, cache.type);
            assertEquals(1.0f, manifold.normal.x, 1e-6f);
            assertEquals(0.0f, manifold.normal.y, 1e-6f);
            assertEquals(0.0f, manifold.normal.z, 1e-6f);
            assertEquals(expected, manifold.points[0].separation, 1e-5f);
            assertEquals(0.5f * distance, manifold.points[0].point.x, 1e-5f);
            assertEquals(0.0f, manifold.points[0].point.y, 1e-5f);
            assertEquals(0.0f, manifold.points[0].point.z, 1e-5f);

            b3LocalManifold manual = new b3LocalManifold(8);
            b3SATCache manualCache = new b3SATCache();
            manualCache.type = b3_manualEdgePairAxis;
            b3CollideHulls(manual, 8, hulls[0].base, hulls[1].base, slideX(distance), manualCache);
            assertEquals(1, manual.pointCount);
            assertEquals(expected, manual.points[0].separation, 1e-5f);
        }

        b3LocalManifold manifold = new b3LocalManifold(8);
        b3SATCache cache = new b3SATCache();
        b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, slideX(1.5f), cache);
        assertEquals(0, manifold.pointCount);
        assertEquals(b3_edgePairAxis, cache.type);
        assertEquals(1.5f - ROOT_2, cache.separation, 1e-5f);
    }

    @Test
    void edgeAxisScaleTest() {
        for (float scale : new float[] { 100.0f, 1.0f, 0.2f }) {
            b3BoxHull[] hulls = crossedEdgeHulls(0.5f * scale);
            float expected = -0.002f;
            float distance = scale * ROOT_2 + expected;
            float tolerance = 1e-5f * scale + 1e-6f;
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3SATCache cache = new b3SATCache();
            b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, slideX(distance), cache);
            assertEquals(1, manifold.pointCount);
            assertEquals(b3_edgePairAxis, cache.type);
            assertEquals(1.0f, manifold.normal.x, 1e-6f);
            assertEquals(expected, manifold.points[0].separation, tolerance);
            assertEquals(0.5f * distance, manifold.points[0].point.x, tolerance);
            assertEquals(0.0f, manifold.points[0].point.y, tolerance);
            assertEquals(0.0f, manifold.points[0].point.z, tolerance);
        }
    }

    @Test
    void edgeCacheTest() {
        b3BoxHull[] hulls = crossedEdgeHulls(0.5f);
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3SATCache cache = new b3SATCache();
        b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, slideX(1.41f), cache);
        assertEquals(1, manifold.pointCount);
        assertEquals(b3_edgePairAxis, cache.type);
        assertEquals(0, cache.indexA & 1);
        assertTrue(cache.indexA < hulls[0].base.edgeCount);
        assertEquals(0, cache.indexB & 1);
        assertTrue(cache.indexB < hulls[1].base.edgeCount);
        float seededSeparation = cache.separation;
        assertEquals(1.41f - ROOT_2, seededSeparation, 1e-5f);

        b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, slideX(1.4105f), cache);
        assertEquals(1, manifold.pointCount);
        assertEquals(seededSeparation, cache.separation);
        assertEquals(1.4105f - ROOT_2, manifold.points[0].separation, 1e-5f);
        assertEquals(1.0f, manifold.normal.x, 1e-6f);

        b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, slideX(1.5f), cache);
        assertEquals(0, manifold.pointCount);
        assertEquals(seededSeparation, cache.separation);
    }

    @Test
    void edgeEndpointTest() {
        b3BoxHull[] hulls = crossedEdgeHulls(0.5f);
        float distance = 1.41f;
        float expected = distance - ROOT_2;
        b3SATCache cache = new b3SATCache();
        cache.type = b3_manualEdgePairAxis;
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base,
                new b3Transform(new b3Vec3(distance, 0.49f, 0), b3Quat_identity), cache);
        assertEquals(1, manifold.pointCount);
        assertEquals(expected, manifold.points[0].separation, 1e-5f);
        assertEquals(0.49f, manifold.points[0].point.y, 1e-5f);

        cache = new b3SATCache();
        cache.type = b3_manualEdgePairAxis;
        manifold = new b3LocalManifold(8);
        b3Transform offEnd = new b3Transform(new b3Vec3(distance, 0.55f, 0), b3Quat_identity);
        b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, offEnd, cache);
        assertEquals(0, manifold.pointCount);
        assertEquals(b3_invalidAxis, cache.type);
        b3SATCache fresh = new b3SATCache();
        b3CollideHulls(manifold, 8, hulls[0].base, hulls[1].base, offEnd, fresh);
        assertEquals(0, manifold.pointCount);
        assertTrue(fresh.separation > 0.0f);
    }

    @Test
    void parallelEdgeTest() {
        b3BoxHull hullA = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3BoxHull hullB = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        float overlap = 0.01f;
        for (b3Vec3 axis : TILT_AXES) {
            for (float angle : TILT_ANGLES) {
                b3Transform transform = new b3Transform(new b3Vec3(0, 1.0f - overlap, 0),
                        exactQuat(axis, angle));
                b3LocalManifold manifold = new b3LocalManifold(8);
                b3SATCache cache = new b3SATCache();
                b3CollideHulls(manifold, 8, hullA.base, hullB.base, transform, cache);
                assertEquals(4, manifold.pointCount);
                assertTrue(cache.type == b3_faceAxisA || cache.type == b3_faceAxisB);
                assertTrue(b3Dot(manifold.normal, AXIS_Y) > 0.998f);
                float bound = HALF_DIAGONAL * angle + 1e-5f;
                for (int k = 0; k < manifold.pointCount; ++k) {
                    assertEquals(-overlap, manifold.points[k].separation, bound);
                }
            }
        }
    }

    @Test
    void parallelEdgeManualTest() {
        b3BoxHull hullA = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3BoxHull hullB = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        float overlap = 0.01f;
        for (b3Vec3 axis : TILT_AXES) {
            for (float angle : TILT_ANGLES) {
                b3Transform transform = new b3Transform(new b3Vec3(0, 1.0f - overlap, 0),
                        exactQuat(axis, angle));
                b3LocalManifold manifold = new b3LocalManifold(8);
                b3SATCache cache = new b3SATCache();
                cache.type = b3_manualEdgePairAxis;
                b3CollideHulls(manifold, 8, hullA.base, hullB.base, transform, cache);
                if (angle == 0.0f) {
                    assertEquals(0, manifold.pointCount);
                    assertEquals(b3_manualEdgePairAxis, cache.type);
                } else if (manifold.pointCount > 0) {
                    assertEquals(1, manifold.pointCount);
                    assertTrue(b3Dot(manifold.normal, AXIS_Y) > 0.99f);
                    float separation = manifold.points[0].separation;
                    assertTrue(separation <= 0.0f);
                    assertTrue(separation >= -overlap - HALF_DIAGONAL * angle - 1e-4f);
                }
            }
        }
    }

    @Test
    void overlapNeverEmptyTest() {
        b3BoxHull hullA = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3BoxHull hullB = b3MakeBoxHull(0.4f, 0.6f, 0.5f);
        seed = 12345;
        for (int i = 0; i < 2000; ++i) {
            b3Vec3 axis = nextDirection();
            float angle = (i & 1) != 0 ? nextFloat(-0.01f, 0.01f) : nextFloat(-B3_PI, B3_PI);
            b3Vec3 offset = b3MulSV(0.4f, nextDirection());
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3CollideHulls(manifold, 8, hullA.base, hullB.base,
                    new b3Transform(offset, exactQuat(axis, angle)), new b3SATCache());
            assertTrue(manifold.pointCount > 0, "sample " + i);
            assertEquals(1.0f, b3Length(manifold.normal), 1e-5f);
            assertTrue(minSeparation(manifold) < 0.0f);
        }
    }

    @Test
    void ridgeCrossingTest() {
        b3BoxHull hullA = b3MakeTransformedBoxHull(1.5f, .1f, .1f, exactRotation(AXIS_X, .25f * B3_PI));
        b3BoxHull hullB = b3MakeTransformedBoxHull(1.5f, .1f, .1f, exactRotation(AXIS_X, .25f * B3_PI));
        float ridgeY = .1f * ROOT_2;
        // Shallow crossings and nearly parallel deep overlaps retain the roof face contact.
        for (int regime = 0; regime < 2; regime++) {
            float overlap = regime == 0 ? .01f : .05f;
            float lift = 2 * ridgeY - overlap;
            float[] angles = regime == 0 ? new float[] { 0, 1e-3f, .02f, .1f, .5f }
                    : new float[] { 0, 1e-4f, 1e-3f, .003f };
            for (float angle : angles) {
                b3LocalManifold manifold = new b3LocalManifold(8);
                b3SATCache cache = new b3SATCache();
                b3CollideHulls(manifold, 8, hullA.base, hullB.base,
                        new b3Transform(new b3Vec3(0, lift, 0), exactQuat(AXIS_Y, angle)), cache);
                assertEquals(4, manifold.pointCount);
                assertTrue(cache.type == b3_faceAxisA || cache.type == b3_faceAxisB);
                assertEquals(HALF_ROOT_2, manifold.normal.y, 1e-4f);
                float separation = minSeparation(manifold);
                assertTrue(separation < -HALF_ROOT_2 * overlap + 1e-4f);
                assertTrue(separation > -ROOT_2 * overlap - 1e-4f);
            }
        }
        // Deeper crossings switch to the edge axis when it beats the face by more than slop.
        float overlap = .05f;
        float lift = 2 * ridgeY - overlap;
        for (float angle : new float[] { .05f, .1f, .2f, .5f }) {
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3SATCache cache = new b3SATCache();
            b3CollideHulls(manifold, 8, hullA.base, hullB.base,
                    new b3Transform(new b3Vec3(0, lift, 0), exactQuat(AXIS_Y, angle)), cache);
            assertEquals(1, manifold.pointCount);
            assertEquals(b3_edgePairAxis, cache.type);
            assertEquals(0, manifold.normal.x, 1e-4f);
            assertEquals(1, manifold.normal.y, 1e-4f);
            assertEquals(0, manifold.normal.z, 1e-4f);
            assertEquals(-overlap, manifold.points[0].separation, 1e-4f);
            assertEquals(ridgeY - .5f * overlap, manifold.points[0].point.y, 1e-4f);
            assertEquals(0, manifold.points[0].point.x, .01f);
            assertEquals(0, manifold.points[0].point.z, .01f);
        }
    }

    @Test
    void triangleEdgeTest() {
        float beta = 20.0f * B3_PI / 180.0f;
        float gamma = 30.0f * B3_PI / 180.0f;
        b3BoxHull hull = b3MakeTransformedBoxHull(0.5f, 0.5f, 0.5f,
                exactRotation(AXIS_X, 0.25f * B3_PI));
        b3Vec3 triNormal = new b3Vec3((float) Math.sin(beta), (float) Math.cos(beta), 0);
        b3Vec3 triEdge = new b3Vec3((float) Math.sin(gamma) * (float) Math.cos(beta),
                -(float) Math.sin(gamma) * (float) Math.sin(beta), (float) Math.cos(gamma));
        b3Vec3 axis = b3Normalize(b3Cross(AXIS_X, triEdge));
        b3Vec3 hullPoint = new b3Vec3(0, -HALF_ROOT_2, 0);
        for (float gap : new float[] { 0.03f, 0.01f, 0.0f, -0.01f, -0.1f }) {
            b3Vec3[] triangle = triangleAt(hullPoint, axis, gap, triNormal, triEdge);
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3SATCache cache = new b3SATCache();
            cache.type = b3_manualEdgePairAxis;
            b3CollideHullAndTriangle(manifold, 8, hull.base, triangle[0], triangle[1], triangle[2],
                    0, cache, true);
            b3Vec3 expectedNormal = b3Neg(axis);
            b3Vec3 expectedPoint = b3MulAdd(hullPoint, 0.5f * gap, axis);
            assertEquals(1, manifold.pointCount);
            assertEquals(b3_edgePairAxis, cache.type);
            assertVec(expectedNormal, manifold.normal, 1e-5f);
            assertEquals(gap, manifold.points[0].separation, 1e-5f);
            assertVec(expectedPoint, manifold.points[0].point, 1e-5f);
        }
        for (float gap : new float[] { 0.03f, 0.05f }) {
            b3Vec3[] triangle = triangleAt(hullPoint, axis, gap, triNormal, triEdge);
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3SATCache cache = new b3SATCache();
            b3CollideHullAndTriangle(manifold, 8, hull.base, triangle[0], triangle[1], triangle[2],
                    0, cache, true);
            assertEquals(0, manifold.pointCount);
            assertEquals(b3_edgePairAxis, cache.type);
            assertEquals(gap, cache.separation, 1e-5f);
        }
    }

    @Test
    void triangleParallelEdgeTest() {
        b3BoxHull hull = b3MakeTransformedBoxHull(0.5f, 0.5f, 0.5f,
                exactRotation(AXIS_X, 0.25f * B3_PI));
        float overlap = 0.01f;
        float y = -HALF_ROOT_2 + overlap;
        for (b3Vec3 axis : TILT_AXES) {
            for (float angle : TILT_ANGLES) {
                b3Quat q = exactQuat(axis, angle);
                b3Vec3 v1 = b3RotateVector(q, new b3Vec3(-2, y, -1));
                b3Vec3 v2 = b3RotateVector(q, new b3Vec3(0, y, 2));
                b3Vec3 v3 = b3RotateVector(q, new b3Vec3(2, y, -1));
                b3LocalManifold manifold = new b3LocalManifold(8);
                b3SATCache cache = new b3SATCache();
                b3CollideHullAndTriangle(manifold, 8, hull.base, v1, v2, v3, 0, cache, true);
                assertEquals(4, manifold.pointCount);
                assertEquals(b3_faceAxisA, cache.type);
                assertTrue(b3Dot(manifold.normal, AXIS_Y) > 0.99f);
                assertEquals(-overlap, minSeparation(manifold), HALF_DIAGONAL * angle + 1e-5f);
            }
        }
    }

    @Test
    void edgeAxisOracleTest() {
        b3BoxHull hullA = b3MakeTransformedBoxHull(0.5f, 0.5f, 0.5f,
                exactRotation(AXIS_Y, 0.25f * B3_PI));
        float[] rolls = { 0.18f * B3_PI, 0.25f * B3_PI, 0.32f * B3_PI };
        float[] yaws = { -0.35f, -0.15f, 0.0f, 0.15f, 0.35f };
        float[] distances = { 1.38f, 1.40f, ROOT_2, 1.44f };
        int contacts = 0;
        for (float roll : rolls) {
            b3BoxHull hullB = b3MakeTransformedBoxHull(0.5f, 0.5f, 0.5f,
                    exactRotation(AXIS_Z, roll));
            for (float yaw : yaws) {
                for (float distance : distances) {
                    b3Transform transform = new b3Transform(new b3Vec3(distance, 0, 0),
                            exactQuat(AXIS_Y, yaw));
                    b3LocalManifold manifold = new b3LocalManifold(8);
                    b3SATCache cache = new b3SATCache();
                    b3CollideHulls(manifold, 8, hullA.base, hullB.base, transform, cache);
                    if (cache.type != b3_edgePairAxis || manifold.pointCount != 1) {
                        continue;
                    }
                    b3Vec3[] edgeA = hullEdgeSegment(hullA.base, cache.indexA, b3Transform_identity);
                    b3Vec3[] edgeB = hullEdgeSegment(hullB.base, cache.indexB, transform);
                    b3Vec3 orient = b3Sub(b3TransformPoint(transform, hullB.base.center), hullA.base.center);
                    checkEdgeContact(manifold, edgeA[0], edgeA[1], edgeB[0], edgeB[1], orient,
                            0.0f, 2e-4f, 2e-4f, 2e-3f);
                    ++contacts;
                }
            }
        }
        assertTrue(contacts >= 15);
    }

    @Test
    void edgeAxisRandomOracleTest() {
        seed = 246813579;
        int contacts = 0;
        for (int i = 0; i < 2000; ++i) {
            float angleA = nextFloat(0.2f, 0.5f) * B3_PI;
            float angleB = nextFloat(0.2f, 0.5f) * B3_PI;
            b3BoxHull hullA = b3MakeTransformedBoxHull(0.5f, 0.5f, 0.5f,
                    exactRotation(nextDirection(), angleA));
            b3BoxHull hullB = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
            float distance = nextFloat(1.2f, 1.55f);
            b3Transform transform = new b3Transform(b3MulSV(distance, nextDirection()),
                    exactQuat(nextDirection(), angleB));
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3SATCache cache = new b3SATCache();
            b3CollideHulls(manifold, 8, hullA.base, hullB.base, transform, cache);
            if (cache.type != b3_edgePairAxis || manifold.pointCount != 1) {
                continue;
            }
            b3Vec3[] edgeA = hullEdgeSegment(hullA.base, cache.indexA, b3Transform_identity);
            b3Vec3[] edgeB = hullEdgeSegment(hullB.base, cache.indexB, transform);
            float sine = b3Length(b3Cross(b3Normalize(edgeA[1]), b3Normalize(edgeB[1])));
            if (sine < 0.1f) {
                continue;
            }
            b3Vec3 orient = b3Sub(b3TransformPoint(transform, hullB.base.center), hullA.base.center);
            checkEdgeContact(manifold, edgeA[0], edgeA[1], edgeB[0], edgeB[1], orient,
                    0.0f, 1e-3f, 1e-3f, 5e-3f);
            ++contacts;
        }
        assertTrue(contacts >= 100, "edge contacts=" + contacts);
    }

    @Test
    void hullCapsuleEdgeDeepTest() {
        b3BoxHull hull = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3Vec3 edgePoint = new b3Vec3(0.5f, 0.5f, 0);
        b3Vec3 edgeDirection = new b3Vec3(0, 0, 1);
        b3Vec3 outward = b3Normalize(new b3Vec3(1, 1, 0));
        int count = 0;
        for (float depth : new float[] { 0.12f, 0.18f, 0.25f }) {
            for (float radius : new float[] { 0.05f, 0.1f, 0.2f }) {
                for (float tilt : new float[] { 0.0f, 0.25f, -0.25f }) {
                    b3Vec3 capsuleDirection = b3Normalize(new b3Vec3(1, -1, tilt));
                    b3Vec3 middle = b3MulAdd(edgePoint, -depth, outward);
                    b3Vec3 c1 = b3MulAdd(middle, -0.5f, capsuleDirection);
                    b3Vec3 c2 = b3MulAdd(middle, 0.5f, capsuleDirection);
                    b3LocalManifold manifold = new b3LocalManifold(8);
                    b3CollideHullAndCapsule(manifold, 8, hull.base, new b3Capsule(c1, c2, radius),
                            b3Transform_identity, new b3SimplexCache());
                    assertEquals(1, manifold.pointCount);
                    assertTrue(manifold.points[0].separation < 0.0f);
                    checkEdgeContact(manifold, edgePoint, edgeDirection, c1, b3Sub(c2, c1), outward,
                            radius, 1e-4f, 1e-4f, 1e-4f);
                    ++count;
                }
            }
        }
        assertEquals(27, count);
    }

    @Test
    void triangleHullEdgeSweepTest() {
        b3BoxHull hull = b3MakeTransformedBoxHull(0.5f, 0.5f, 0.5f,
                exactRotation(AXIS_X, 0.25f * B3_PI));
        b3Vec3 hullEdgePoint = new b3Vec3(0, -HALF_ROOT_2, 0);
        int contacts = 0;
        for (float betaDegrees : new float[] { 8, 20, 32 }) {
            for (float gammaDegrees : new float[] { 20, 35, 50, 70 }) {
                for (float gap : new float[] { 0.02f, 0.0f, -0.03f, -0.08f }) {
                    float beta = betaDegrees * B3_PI / 180.0f;
                    float gamma = gammaDegrees * B3_PI / 180.0f;
                    b3Vec3 triNormal = new b3Vec3((float) Math.sin(beta), (float) Math.cos(beta), 0);
                    b3Vec3 triEdge = new b3Vec3((float) Math.sin(gamma) * (float) Math.cos(beta),
                            -(float) Math.sin(gamma) * (float) Math.sin(beta), (float) Math.cos(gamma));
                    b3Vec3 axis = b3Normalize(b3Cross(AXIS_X, triEdge));
                    b3Vec3[] triangle = triangleAt(hullEdgePoint, axis, gap, triNormal, triEdge);
                    b3Vec3[] edges = triangleEdges(triangle);
                    b3Vec3 triangleCenter = b3MulSV(1.0f / 3.0f,
                            b3Add(triangle[0], b3Add(triangle[1], triangle[2])));
                    b3LocalManifold manifold = new b3LocalManifold(8);
                    b3SATCache cache = new b3SATCache();
                    cache.type = b3_manualEdgePairAxis;
                    b3CollideHullAndTriangle(manifold, 8, hull.base, triangle[0], triangle[1], triangle[2],
                            0, cache, true);
                    if (cache.type != b3_edgePairAxis || manifold.pointCount != 1) {
                        continue;
                    }
                    b3Vec3[] hullEdge = hullEdgeSegment(hull.base, cache.indexB, b3Transform_identity);
                    checkEdgeContact(manifold, triangle[cache.indexA], edges[cache.indexA],
                            hullEdge[0], hullEdge[1], b3Sub(hull.base.center, triangleCenter),
                            0.0f, 1e-4f, 1e-4f, 1e-3f);
                    ++contacts;
                }
            }
        }
        assertTrue(contacts >= 30, "edge contacts=" + contacts);
    }

    @Test
    void capsuleTriangleEdgeDeepTest() {
        b3Vec3[] triangle = { new b3Vec3(-2, 0, 0), new b3Vec3(2, 0, 0), new b3Vec3(0, 0, -2) };
        b3Vec3[] edges = triangleEdges(triangle);
        b3Vec3 triangleCenter = b3MulSV(1.0f / 3.0f,
                b3Add(triangle[0], b3Add(triangle[1], triangle[2])));
        int contacts = 0;
        for (float z : new float[] { -0.05f, -0.03f, -0.01f }) {
            for (float tilt : new float[] { 0.2f, 0.3f, 0.4f }) {
                for (float yaw : new float[] { 0.4f, 0.6f, 0.8f }) {
                    for (float radius : new float[] { 0.05f, 0.1f }) {
                        b3Vec3 direction = b3Normalize(new b3Vec3((float) Math.sin(yaw), tilt,
                                (float) Math.cos(yaw)));
                        b3Vec3 middle = new b3Vec3(0, 0, z);
                        b3Vec3 c1 = b3MulAdd(middle, -0.6f, direction);
                        b3Vec3 c2 = b3MulAdd(middle, 0.6f, direction);
                        b3LocalManifold manifold = new b3LocalManifold(8);
                        b3CollideCapsuleAndTriangle(manifold, 8, new b3Capsule(c1, c2, radius), triangle,
                                new b3SimplexCache());
                        if (manifold.pointCount != 1 || manifold.feature < b3_featureEdge1
                                || manifold.feature > b3_featureEdge3) {
                            continue;
                        }
                        int edgeIndex = manifold.feature - b3_featureEdge1;
                        b3Vec3 capsuleEdge = b3Sub(c2, c1);
                        b3Vec3 capsuleCenter = b3Lerp(c1, c2, 0.5f);
                        checkEdgeContact(manifold, triangle[edgeIndex], edges[edgeIndex], c1, capsuleEdge,
                                b3Sub(capsuleCenter, triangleCenter), radius, 1e-4f, 1e-4f, 2e-4f);
                        ++contacts;
                    }
                }
            }
        }
        assertTrue(contacts >= 15, "edge contacts=" + contacts);
    }

    @Test
    void sphereHullSeamTest() {
        b3BoxHull hull = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        float radius = 0.15f;
        float start = 0.5f + radius + 0.4f * 4.0f * B3_LINEAR_SLOP();
        float end = 0.1f;
        int steps = 400;
        float dy = (start - end) / steps;
        float previous = 0.0f;
        int shallow = 0;
        int deep = 0;
        for (int i = 0; i <= steps; ++i) {
            float y = start - i * dy;
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3CollideHullAndSphere(manifold, 8, hull.base,
                    new b3Sphere(new b3Vec3(0, y, 0), radius), b3Transform_identity, new b3SimplexCache());
            assertEquals(1, manifold.pointCount);
            float separation = manifold.points[0].separation;
            assertEquals((y - 0.5f) - radius, separation, 1e-5f);
            assertVec(AXIS_Y, manifold.normal, 1e-5f);
            if (i > 0) {
                assertEquals(dy, previous - separation, 1e-5f);
            }
            previous = separation;
            if (y > 0.5f) {
                ++shallow;
            } else {
                ++deep;
            }
        }
        assertTrue(shallow > 0 && deep > 0);
    }

    @Test
    void capsuleHullSeamTest() {
        b3BoxHull hull = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        float radius = 0.15f;
        float halfLength = 0.3f;
        float start = 0.5f + radius + 0.4f * 4.0f * B3_LINEAR_SLOP();
        float end = 0.1f;
        int steps = 400;
        float dy = (start - end) / steps;
        float previous = 0.0f;
        int shallow = 0;
        int deep = 0;
        for (int i = 0; i <= steps; ++i) {
            float y = start - i * dy;
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3CollideHullAndCapsule(manifold, 8, hull.base,
                    new b3Capsule(new b3Vec3(-halfLength, y, 0), new b3Vec3(halfLength, y, 0), radius),
                    b3Transform_identity, new b3SimplexCache());
            assertTrue(manifold.pointCount >= 1);
            float expected = (y - 0.5f) - radius;
            for (int k = 0; k < manifold.pointCount; ++k) {
                assertEquals(expected, manifold.points[k].separation, 1e-5f);
            }
            assertVec(AXIS_Y, manifold.normal, 1e-5f);
            float separation = minSeparation(manifold);
            if (i > 0) {
                assertEquals(dy, previous - separation, 1e-5f);
            }
            previous = separation;
            if (y > 0.5f) {
                ++shallow;
            } else {
                ++deep;
            }
        }
        assertTrue(shallow > 0 && deep > 0);
    }

    private static b3Vec3[] triangleAt(b3Vec3 hullPoint, b3Vec3 axis, float gap,
            b3Vec3 triNormal, b3Vec3 triEdge) {
        b3Vec3 point = b3MulAdd(hullPoint, gap, axis);
        b3Vec3 v1 = b3MulAdd(point, -1.0f, triEdge);
        b3Vec3 v2 = b3MulAdd(point, 1.0f, triEdge);
        b3Vec3 v3 = b3MulAdd(v1, 1.5f, b3Cross(triNormal, triEdge));
        return new b3Vec3[] { v1, v2, v3 };
    }

    private static b3Vec3[] triangleEdges(b3Vec3[] triangle) {
        return new b3Vec3[] { b3Sub(triangle[1], triangle[0]), b3Sub(triangle[2], triangle[1]),
                b3Sub(triangle[0], triangle[2]) };
    }

    private static b3Vec3[] hullEdgeSegment(b3HullData hull, int edgeIndex, b3Transform transform) {
        b3HullHalfEdge edge = hull.edges[edgeIndex];
        b3Vec3 tail = b3TransformPoint(transform, hull.points[edge.origin]);
        b3Vec3 head = b3TransformPoint(transform, hull.points[hull.edges[edge.twin].origin]);
        return new b3Vec3[] { tail, b3Sub(head, tail) };
    }

    private static void checkEdgeContact(b3LocalManifold manifold, b3Vec3 p1, b3Vec3 e1,
            b3Vec3 p2, b3Vec3 e2, b3Vec3 orientRef, float radius,
            float normalTolerance, float separationTolerance,
            float pointTolerance) {
        b3Vec3 axis = b3Normalize(b3Cross(e1, e2));
        if (b3Dot(axis, orientRef) < 0.0f) {
            axis = b3Neg(axis);
        }
        assertVec(axis, manifold.normal, normalTolerance);
        assertEquals(0.0f, b3Dot(manifold.normal, b3Normalize(e1)), normalTolerance);
        assertEquals(0.0f, b3Dot(manifold.normal, b3Normalize(e2)), normalTolerance);
        b3SegmentDistanceResult closest = b3LineDistance(p1, e1, p2, e2);
        float expectedSeparation = b3Dot(axis, b3Sub(closest.point2, closest.point1)) - radius;
        assertEquals(expectedSeparation, manifold.points[0].separation, separationTolerance);
        b3Vec3 expectedPoint = b3MulSV(0.5f,
                b3Add(b3MulSub(closest.point1, radius, axis), closest.point2));
        assertVec(expectedPoint, manifold.points[0].point, pointTolerance);
    }

    private float nextFloat(float lower, float upper) {
        seed = 1664525 * seed + 1013904223;
        float t = (float) (seed >>> 8) / (float) (1 << 24);
        return lower + t * (upper - lower);
    }

    private b3Vec3 nextDirection() {
        return b3Normalize(new b3Vec3(nextFloat(-1, 1), nextFloat(-1, 1), nextFloat(-1, 1)));
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance);
        assertEquals(expected.y, actual.y, tolerance);
        assertEquals(expected.z, actual.z, tolerance);
    }
}
