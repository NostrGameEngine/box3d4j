package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CollideCapsuleAndTriangle;
import static org.ngengine.box3d4j.B3.b3CollideCapsules;
import static org.ngengine.box3d4j.B3.b3CollideHullAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideHullAndTriangle;
import static org.ngengine.box3d4j.B3.b3CollideHulls;
import static org.ngengine.box3d4j.B3.b3CollideSphereAndTriangle;
import static org.ngengine.box3d4j.B3.b3CollideSpheres;
import static org.ngengine.box3d4j.B3.b3FlipPair;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeFeatureId;
import static org.ngengine.box3d4j.B3.b3MakeFeaturePair;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3_allFlatEdges;
import static org.ngengine.box3d4j.B3.b3_backsideAxis;
import static org.ngengine.box3d4j.B3.b3_edgePairAxis;
import static org.ngengine.box3d4j.B3.b3_faceAxisA;
import static org.ngengine.box3d4j.B3.b3_faceAxisB;
import static org.ngengine.box3d4j.B3.b3_featureShapeA;
import static org.ngengine.box3d4j.B3.b3_featureShapeB;
import static org.ngengine.box3d4j.B3.b3_featureTriangleFace;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class ManifoldTest {
    @Test
    void featurePairsRoundTripAndPrimitiveContactsRespectCapacity() {
        b3FeaturePair pair = b3MakeFeaturePair(b3_featureShapeA, 7, b3_featureShapeB, 11);
        assertEquals(0x0007010B, b3MakeFeatureId(pair));
        b3FeaturePair flipped = b3FlipPair(pair);
        assertEquals(0x000B0107, b3MakeFeatureId(flipped));

        b3LocalManifold manifold = new b3LocalManifold(2);
        b3CollideSpheres(manifold, 2, new b3Sphere(new b3Vec3(), 1),
                new b3Sphere(new b3Vec3(1.5f, 0, 0), 0.75f), b3Transform_identity);
        assertEquals(1, manifold.pointCount);
        assertEquals(-0.25f, manifold.points[0].separation, 1e-6f);

        b3LocalManifold gated = new b3LocalManifold(0);
        b3CollideSpheres(gated, 0, new b3Sphere(new b3Vec3(), 1),
                new b3Sphere(new b3Vec3(), 1), b3Transform_identity);
        assertEquals(0, gated.pointCount);
    }

    @Test
    void capsuleAndHullContactsCoverOneTwoAndZeroPointResults() {
        b3Capsule capsuleA = new b3Capsule(new b3Vec3(-1, 0, 0), new b3Vec3(1, 0, 0), 0.5f);
        b3Capsule capsuleB = new b3Capsule(new b3Vec3(-1, 0.8f, 0), new b3Vec3(1, 0.8f, 0), 0.5f);
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3CollideCapsules(manifold, 8, capsuleA, capsuleB, b3Transform_identity);
        assertEquals(2, manifold.pointCount);
        assertTrue(manifold.points[0].separation < 0.0f);

        b3HullData box = b3MakeCubeHull(1).base;
        b3SimplexCache cache = new b3SimplexCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndCapsule(manifold, 8, box,
                new b3Capsule(new b3Vec3(1.4f, -0.5f, 0), new b3Vec3(1.4f, 0.5f, 0), 0.5f),
                b3Transform_identity, cache);
        assertEquals(2, manifold.pointCount);

        manifold = new b3LocalManifold(8);
        b3CollideHullAndCapsule(manifold, 8, box,
                new b3Capsule(new b3Vec3(3, -0.5f, 0), new b3Vec3(3, 0.5f, 0), 0.5f),
                b3Transform_identity, new b3SimplexCache());
        assertEquals(0, manifold.pointCount);
    }

    @Test
    void hullSatBuildsFaceContactsAndCachesSeparatingAxes() {
        b3HullData boxA = b3MakeCubeHull(1).base;
        b3HullData boxB = b3MakeBoxHull(0.75f, 0.8f, 0.6f).base;
        b3SATCache cache = new b3SATCache();
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, boxA, boxB,
                new b3Transform(new b3Vec3(1.5f, 0, 0), b3Quat_identity), cache);
        assertTrue(manifold.pointCount >= 1 && manifold.pointCount <= 4);
        assertTrue(cache.type == b3_faceAxisA || cache.type == b3_faceAxisB || cache.type == b3_edgePairAxis);

        cache = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, boxA, boxB,
                new b3Transform(new b3Vec3(4, 0, 0), b3Quat_identity), cache);
        assertEquals(0, manifold.pointCount);
        assertEquals(b3_faceAxisA, cache.type);
        assertTrue(cache.separation > 0.0f);
    }

    @Test
    void sphereTriangleReportsFaceEdgeAndBackfaceFeatures() {
        b3Vec3[] triangle = { new b3Vec3(-2, 0, -2), new b3Vec3(0, 0, 2), new b3Vec3(2, 0, -2) };
        b3LocalManifold manifold = new b3LocalManifold(2);
        b3CollideSphereAndTriangle(manifold, 2, new b3Sphere(new b3Vec3(0, 0.4f, 0), 0.5f), triangle);
        assertEquals(1, manifold.pointCount);
        assertEquals(b3_featureTriangleFace, manifold.feature);
        assertEquals(-0.1f, manifold.points[0].separation, 1e-6f);

        manifold = new b3LocalManifold(2);
        b3CollideSphereAndTriangle(manifold, 2, new b3Sphere(new b3Vec3(0, -0.2f, 0), 0.5f), triangle);
        assertEquals(0, manifold.pointCount);
    }

    @Test
    void capsuleTriangleBuildsClippedFaceContactsAndMissesAtDistance() {
        b3Vec3[] triangle = { new b3Vec3(-2, 0, -2), new b3Vec3(0, 0, 2), new b3Vec3(2, 0, -2) };
        b3LocalManifold manifold = new b3LocalManifold(4);
        b3CollideCapsuleAndTriangle(manifold, 4,
                new b3Capsule(new b3Vec3(-0.5f, 0.4f, 0), new b3Vec3(0.5f, 0.4f, 0), 0.5f),
                triangle, new b3SimplexCache());
        assertEquals(2, manifold.pointCount);
        assertEquals(b3_featureTriangleFace, manifold.feature);

        manifold = new b3LocalManifold(4);
        b3CollideCapsuleAndTriangle(manifold, 4,
                new b3Capsule(new b3Vec3(-0.5f, 2, 0), new b3Vec3(0.5f, 2, 0), 0.5f),
                triangle, new b3SimplexCache());
        assertEquals(0, manifold.pointCount);
    }

    @Test
    void hullTriangleUsesSatCacheAndBacksideHysteresis() {
        b3HullData box = b3MakeCubeHull(1).base;
        b3Vec3 v1 = new b3Vec3(-3, -0.8f, -3);
        b3Vec3 v2 = new b3Vec3(0, -0.8f, 3);
        b3Vec3 v3 = new b3Vec3(3, -0.8f, -3);
        b3SATCache cache = new b3SATCache();
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3CollideHullAndTriangle(manifold, 8, box, v1, v2, v3, b3_allFlatEdges, cache);
        // Native 804557e preserves all six clipped points when capacity permits.
        assertEquals(6, manifold.pointCount);
        assertNotEquals(b3_invalidAxis, cache.type);

        b3SATCache backCache = new b3SATCache();
        manifold = new b3LocalManifold(8);
        b3CollideHullAndTriangle(manifold, 8, box, new b3Vec3(-3, 0.8f, -3),
                new b3Vec3(0, 0.8f, 3), new b3Vec3(3, 0.8f, -3), 0, backCache);
        assertEquals(0, manifold.pointCount);
        assertEquals(b3_backsideAxis, backCache.type);
        float cachedSeparation = backCache.separation;
        b3CollideHullAndTriangle(manifold, 8, box, new b3Vec3(-3, 0.8f, -3),
                new b3Vec3(0, 0.8f, 3), new b3Vec3(3, 0.8f, -3), 0, backCache);
        assertEquals(cachedSeparation, backCache.separation);
    }
}
