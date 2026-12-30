package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Distance;
import static org.ngengine.box3d4j.B3.b3GetSweepTransform;
import static org.ngengine.box3d4j.B3.b3IsNormalized;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3NLerp;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3SegmentDistance;
import static org.ngengine.box3d4j.B3.b3ShapeCast;
import static org.ngengine.box3d4j.B3.b3ShapeCastSphere;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TimeOfImpact;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_toiStateHit;
import static org.ngengine.box3d4j.B3.b3_toiStateOverlapped;
import static org.ngengine.box3d4j.B3.b3_toiStateSeparated;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * GJK portions translated from upstream test_distance.c.
 */
final class DistanceTest {
    private static final float EPSILON = Math.ulp(1.0f);

    /**
     * Direct translation of upstream test_distance.c / SegmentDistanceTest.
     */
    @Test
    void segmentDistanceMatchesUpstreamDistanceTest() {
        b3SegmentDistanceResult result = b3SegmentDistance(
                new b3Vec3(-1.0f, -1.0f, 0.0f),
                new b3Vec3(-1.0f, 1.0f, 0.0f),
                new b3Vec3(2.0f, 0.0f, 0.0f),
                new b3Vec3(1.0f, 0.0f, 0.0f));

        assertEquals(0.5f, result.fraction1, EPSILON);
        assertEquals(1.0f, result.fraction2, EPSILON);
        assertVec(new b3Vec3(-1.0f, 0.0f, 0.0f), result.point1, EPSILON);
        assertVec(new b3Vec3(1.0f, 0.0f, 0.0f), result.point2, EPSILON);
    }

    @Test
    void separatedPlanarProxiesMatchUpstreamDistanceCase() {
        b3Vec3[] a = {
                new b3Vec3(-1, -1, 0), new b3Vec3(1, -1, 0),
                new b3Vec3(1, 1, 0), new b3Vec3(-1, 1, 0)
        };
        b3Vec3[] b = { new b3Vec3(2, -1, 0), new b3Vec3(2, 1, 0) };
        b3DistanceInput input = input(a, 0, b, 0, b3Transform_identity, false);
        b3SimplexCache cache = new b3SimplexCache();
        b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
        assertEquals(1.0f, output.distance, EPSILON);
        assertVec(new b3Vec3(1, -1, 0), output.pointA, EPSILON);
        assertVec(new b3Vec3(2, -1, 0), output.pointB, EPSILON);
        assertVec(b3Vec3_axisX, output.normal, EPSILON);
        assertTrue(output.iterations > 0);
        assertTrue(cache.count > 0);
    }

    @Test
    void threeDimensionalSeparatedAndOverlappingTetrahedraAreHandled() {
        b3Vec3[] tetra = {
                new b3Vec3(1, 0, -0.5f), new b3Vec3(-1, 0, -0.5f),
                new b3Vec3(0, 1, 0.5f), new b3Vec3(0, -1, 0.5f)
        };
        b3Transform separated = new b3Transform(new b3Vec3(4, 0.25f, -0.5f),
                b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1, 2, 3)), 0.35f));
        b3DistanceOutput gap = b3ShapeDistance(input(tetra, 0, tetra, 0, separated, false),
                new b3SimplexCache(), new b3Simplex[16], 16);
        assertTrue(gap.distance > 1.5f);
        assertTrue(b3IsNormalized(gap.normal));
        assertEquals(gap.distance, b3Distance(gap.pointA, gap.pointB), 8.0f * EPSILON);

        b3Transform overlap = new b3Transform(new b3Vec3(0.1f, -0.1f, 0.05f), b3Quat_identity);
        b3DistanceOutput inside = b3ShapeDistance(input(tetra, 0, tetra, 0, overlap, false),
                new b3SimplexCache(), null, 0);
        assertEquals(0.0f, inside.distance);
        assertEquals(0.0f, b3Distance(inside.pointA, inside.pointB), 16.0f * EPSILON);
    }

    @Test
    void radiiAndWarmStartCacheFollowUpstreamContract() {
        b3Vec3[] pointA = { new b3Vec3(0, 0, 0) };
        b3Vec3[] pointB = { new b3Vec3(3, 0, 0) };
        b3DistanceInput input = input(pointA, 0.5f, pointB, 0.75f, b3Transform_identity, true);
        b3SimplexCache cache = new b3SimplexCache();
        b3DistanceOutput first = b3ShapeDistance(input, cache, null, 0);
        assertEquals(1.75f, first.distance, EPSILON);
        assertVec(new b3Vec3(0.5f, 0, 0), first.pointA, EPSILON);
        assertVec(new b3Vec3(2.25f, 0, 0), first.pointB, EPSILON);

        b3DistanceOutput warm = b3ShapeDistance(input, cache, null, 0);
        assertEquals(first.distance, warm.distance, 0.0f);
        assertVec(first.pointA, warm.pointA, 0.0f);
        assertVec(first.pointB, warm.pointB, 0.0f);
    }

    @Test
    void shapeCastMatchesUpstreamDistanceTest() {
        b3Vec3[] a = {
                new b3Vec3(-1, -1, 0), new b3Vec3(1, -1, 0),
                new b3Vec3(1, 1, 0), new b3Vec3(-1, 1, 0)
        };
        b3Vec3[] b = { new b3Vec3(2, -1, 0), new b3Vec3(2, 1, 0) };
        b3ShapeCastPairInput input = new b3ShapeCastPairInput();
        input.proxyA = new b3ShapeProxy(a, a.length, 0.0f);
        input.proxyB = new b3ShapeProxy(b, b.length, 0.0f);
        input.transform = b3Transform_identity.copy();
        input.translationB = new b3Vec3(-2.0f, 0.0f, 0.0f);
        input.maxFraction = 1.0f;
        b3CastOutput output = b3ShapeCast(input);
        assertTrue(output.hit);
        assertEquals(0.5f, output.fraction, 0.005f);
        assertVec(new b3Vec3(1.0f, -1.0f, 0.0f), output.point, 0.005f);
        assertVec(b3Vec3_axisX, output.normal, 0.005f);
    }

    @Test
    void publicShapeWrappersAndSweepUseTheSameRelativeFrame() {
        b3Sphere fixed = new b3Sphere(b3Vec3_zero, 1.0f);
        b3ShapeCastInput cast = new b3ShapeCastInput();
        cast.proxy = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(4, 0, 0) }, 1, 0.5f);
        cast.translation = new b3Vec3(-5, 0, 0);
        cast.maxFraction = 1.0f;
        b3CastOutput hit = b3ShapeCastSphere(fixed, cast);
        assertTrue(hit.hit);
        assertEquals((4.0f - 1.0f - 0.5f + B3_LINEAR_SLOP()) / 5.0f, hit.fraction, 0.002f);

        b3Sweep sweep = new b3Sweep();
        sweep.localCenter = new b3Vec3(0.25f, 0, 0);
        sweep.c1 = new b3Vec3(1, 2, 3);
        sweep.c2 = new b3Vec3(5, 2, 3);
        sweep.q2 = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
        b3Transform middle = b3GetSweepTransform(sweep, 0.5f);
        b3Quat expectedRotation = b3NLerp(sweep.q1, sweep.q2, 0.5f);
        assertVec(
                b3Sub(b3Lerp(sweep.c1, sweep.c2, 0.5f), b3RotateVector(expectedRotation, sweep.localCenter)),
                middle.p, 0.0f);
    }

    @Test
    void timeOfImpactMatchesUpstreamDistanceTest() {
        b3Vec3[] a = {
                new b3Vec3(-1, -1, 0), new b3Vec3(1, -1, 0),
                new b3Vec3(1, 1, 0), new b3Vec3(-1, 1, 0)
        };
        b3Vec3[] b = { new b3Vec3(2, -1, 0), new b3Vec3(2, 1, 0) };
        b3TOIInput input = new b3TOIInput();
        input.proxyA = new b3ShapeProxy(a, a.length, 0.0f);
        input.proxyB = new b3ShapeProxy(b, b.length, 0.0f);
        input.sweepB.c2 = new b3Vec3(-2.0f, 0.0f, 0.0f);
        input.maxFraction = 1.0f;
        b3TOIOutput output = b3TimeOfImpact(input);
        assertEquals(b3_toiStateHit, output.state);
        assertEquals(0.5f, output.fraction, 0.005f);
        assertVec(new b3Vec3(1.0f, -1.0f, 0.0f), output.point, 0.01f);
        assertVec(b3Vec3_axisX, output.normal, 0.01f);
        assertTrue(output.distanceIterations > 0);
        assertTrue(output.rootIterations > 0);
    }

    @Test
    void timeOfImpactDistinguishesOverlapAndSeparatedSweeps() {
        b3Vec3[] point = { new b3Vec3() };
        b3TOIInput overlap = new b3TOIInput();
        overlap.proxyA = new b3ShapeProxy(point, 1, 1.0f);
        overlap.proxyB = new b3ShapeProxy(point, 1, 1.0f);
        overlap.maxFraction = 1.0f;
        assertEquals(b3_toiStateOverlapped, b3TimeOfImpact(overlap).state);

        b3TOIInput separated = new b3TOIInput();
        separated.proxyA = new b3ShapeProxy(point, 1, 0.5f);
        separated.proxyB = new b3ShapeProxy(point, 1, 0.5f);
        separated.sweepB.c1 = new b3Vec3(4, 0, 0);
        separated.sweepB.c2 = new b3Vec3(6, 0, 0);
        separated.maxFraction = 1.0f;
        b3TOIOutput miss = b3TimeOfImpact(separated);
        assertEquals(b3_toiStateSeparated, miss.state);
        assertEquals(1.0f, miss.fraction);
    }

    private static b3DistanceInput input(b3Vec3[] a, float radiusA, b3Vec3[] b, float radiusB,
            b3Transform transform, boolean useRadii) {
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(a, a.length, radiusA);
        input.proxyB = new b3ShapeProxy(b, b.length, radiusB);
        input.transform = transform.copy();
        input.useRadii = useRadii;
        return input;
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }
}
