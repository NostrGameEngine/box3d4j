package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AABB_Area;
import static org.ngengine.box3d4j.B3.b3AABB_Center;
import static org.ngengine.box3d4j.B3.b3AABB_Contains;
import static org.ngengine.box3d4j.B3.b3AABB_Extents;
import static org.ngengine.box3d4j.B3.b3AABB_Inflate;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Atan2;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3InvMulQuat;
import static org.ngengine.box3d4j.B3.b3InvMulTransforms;
import static org.ngengine.box3d4j.B3.b3InvTransformPoint;
import static org.ngengine.box3d4j.B3.b3InvertMatrix;
import static org.ngengine.box3d4j.B3.b3IsDoublePrecision;
import static org.ngengine.box3d4j.B3.b3IsValidAABB;
import static org.ngengine.box3d4j.B3.b3IsValidFloat;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulMM;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulMV2;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulTransforms;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3NormalizeQuat;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3PointToSegmentDistance;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RayCastAABB;
import static org.ngengine.box3d4j.B3.b3SegmentDistance;
import static org.ngengine.box3d4j.B3.b3Solve2;
import static org.ngengine.box3d4j.B3.b3Solve3;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3ToPos;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3UnwindAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct Java translation of the stable, public portions of upstream test_math.c.
 */
final class MathTest {
    private static final float EPSILON = Math.ulp(1.0f);
    private static final float ATAN_TOL = 0.00004f;

    @Test
    void deterministicAnglesMatchReferenceTolerance() {
        for (float t = -10.0f; t < 10.0f; t += 0.01f) {
            float angle = B3_PI * t;
            b3CosSin cs = b3ComputeCosSin(angle);
            ensureSmall(cs.cosine - (float) Math.cos(angle), 0.002f);
            ensureSmall(cs.sine - (float) Math.sin(angle), 0.002f);

            float unwound = b3UnwindAngle(angle);
            float diff = b3AbsFloat(b3Atan2((float) Math.sin(angle), (float) Math.cos(angle)) - unwound);
            if (diff > B3_PI) {
                diff -= 2.0f * B3_PI;
            }
            ensureSmall(diff, ATAN_TOL);
        }

        specialAtan2(1.0f, 0.0f);
        specialAtan2(-1.0f, 0.0f);
        specialAtan2(0.0f, 1.0f);
        specialAtan2(0.0f, -1.0f);
        specialAtan2(0.0f, 0.0f);
    }

    @Test
    void vectorsTransformsAndQuaternionsFollowUpstreamMath() {
        b3Vec3 zero = b3Vec3_zero.copy();
        b3Vec3 one = new b3Vec3(1.0f, 1.0f, 1.0f);
        b3Vec3 two = new b3Vec3(2.0f, 2.0f, 2.0f);
        assertVec(new b3Vec3(3.0f, 3.0f, 3.0f), b3Add(one, two), 0.0f);
        assertVec(new b3Vec3(-2.0f, -2.0f, -2.0f), b3Sub(zero, two), 0.0f);

        b3Vec3 axis = b3Normalize(new b3Vec3(-0.75f, 0.5f, 1.0f));
        b3Transform transform1 = new b3Transform(new b3Vec3(-2.0f, 3.0f, 0.0f), b3Quat_identity);
        b3Transform transform2 = new b3Transform(new b3Vec3(1.0f, 0.0f, 0.0f),
                b3MakeQuatFromAxisAngle(axis, B3_PI));
        b3Transform transform = b3MulTransforms(transform2, transform1);
        b3Vec3 nested = b3TransformPoint(transform2, b3TransformPoint(transform1, two));
        assertVec(nested, b3TransformPoint(transform, two), 12.0f * EPSILON);
        assertVec(two, b3InvTransformPoint(transform1, b3TransformPoint(transform1, two)), 8.0f * EPSILON);

        b3Transform relative = b3InvMulTransforms(transform1, transform2);
        b3Vec3 relativePoint = b3InvTransformPoint(transform1, b3TransformPoint(transform2, two));
        assertVec(relativePoint, b3TransformPoint(relative, two), 12.0f * EPSILON);

        b3Quat q1 = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -0.5f * B3_PI);
        b3Quat q2 = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, new b3Vec3(0.0f, -1.0f, 0.0f));
        assertVec(q1.v, q2.v, EPSILON);
        ensureSmall(q1.s - q2.s, EPSILON);

        b3Quat q3 = b3NormalizeQuat(new b3Quat(1.0f, -2.0f, 3.0f, 4.0f));
        b3Quat q5 = b3MulQuat(q3, b3InvMulQuat(q3, q1));
        assertVec(q1.v, q5.v, EPSILON);
        ensureSmall(q1.s - q5.s, EPSILON);
    }

    @Test
    void matrixInverseAndSolveMatchUpstreamTest() {
        b3Matrix3 m = new b3Matrix3(new b3Vec3(3.0f, 1.0f, -1.0f),
                new b3Vec3(-1.0f, 3.0f, 1.0f), new b3Vec3(1.0f, -1.0f, 3.0f));
        b3Matrix3 inverse = b3InvertMatrix(m);
        b3Matrix3 identity = b3MulMM(m, inverse);
        assertVec(b3Vec3_axisX, identity.cx, EPSILON);
        assertVec(b3Vec3_axisY, identity.cy, EPSILON);
        assertVec(b3Vec3_axisZ, identity.cz, EPSILON);

        b3Vec3 value = new b3Vec3(1.0f, -2.0f, 3.0f);
        assertVec(value, b3MulMV(inverse, b3MulMV(m, value)), EPSILON);
        assertVec(b3MulMV(inverse, value), b3Solve3(m, value), EPSILON);

        b3Matrix2 m2 = new b3Matrix2(new b3Vec2(3.0f, 1.0f), new b3Vec2(-1.0f, 3.0f));
        b3Vec2 value2 = new b3Vec2(1.0f, -2.0f);
        b3Vec2 solved = b3Solve2(m2, value2);
        b3Vec2 roundTrip = b3MulMV2(m2, solved);
        ensureSmall(roundTrip.x - value2.x, 10.0f * EPSILON);
        ensureSmall(roundTrip.y - value2.y, 10.0f * EPSILON);
    }

    @Test
    void worldBoundaryAndAabbHelpersRoundTrip() {
        assertEquals(Boolean.getBoolean("box3d4j.test.mixedPrecision"), b3IsDoublePrecision());
        b3Vec3 a = new b3Vec3(3.0f, -5.0f, 2.0f);
        b3Vec3 b = new b3Vec3(1.0f, 4.0f, -6.0f);
        b3Pos pa = b3ToPos(a);
        b3Pos pb = b3ToPos(b);
        assertVec(b3Sub(a, b), b3SubPos(pa, pb), 0.0f);
        assertVec(b3Vec3_zero, b3SubPos(b3OffsetPos(pb, b3Sub(a, b)), pa), 0.0f);

        b3AABB box = new b3AABB(new b3Vec3(-2.0f, -1.0f, -3.0f), new b3Vec3(4.0f, 5.0f, 7.0f));
        assertVec(new b3Vec3(1.0f, 2.0f, 2.0f), b3AABB_Center(box), 0.0f);
        assertVec(new b3Vec3(3.0f, 3.0f, 5.0f), b3AABB_Extents(box), 0.0f);
        assertEquals(2.0f * (6.0f * 6.0f + 6.0f * 10.0f + 10.0f * 6.0f), b3AABB_Area(box));
        assertTrue(b3AABB_Contains(b3AABB_Inflate(box, 1.0f), box));
        assertTrue(b3IsValidAABB(box));
    }

    @Test
    void segmentDistancesHandleRegularAndDegenerateInputs() {
        b3SegmentDistanceResult crossing = b3SegmentDistance(
                new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f),
                new b3Vec3(0.0f, -1.0f, 0.0f), new b3Vec3(0.0f, 1.0f, 0.0f));
        assertVec(b3Vec3_zero, crossing.point1, 0.0f);
        assertVec(b3Vec3_zero, crossing.point2, 0.0f);
        assertEquals(0.5f, crossing.fraction1);
        assertEquals(0.5f, crossing.fraction2);

        b3Vec3 point = new b3Vec3(3.0f, 2.0f, 0.0f);
        assertVec(new b3Vec3(2.0f, 0.0f, 0.0f),
                b3PointToSegmentDistance(new b3Vec3(), new b3Vec3(2.0f, 0.0f, 0.0f), point), 0.0f);
    }

    @Test
    void aabbRayCastHandlesSlabsParallelRaysAndPoints() {
        b3AABB box = new b3AABB(new b3Vec3(-2, -1, -3), new b3Vec3(2, 1, 3));
        float[] min = { -1 };
        float[] max = { -1 };
        assertTrue(b3RayCastAABB(box, new b3Vec3(-5, 0, 0), new b3Vec3(5, 0, 0), min, max));
        assertEquals(0.3f, min[0], EPSILON);
        assertEquals(0.7f, max[0], EPSILON);
        assertFalse(b3RayCastAABB(box, new b3Vec3(-5, 2, 0), new b3Vec3(5, 2, 0), min, max));
        assertTrue(b3RayCastAABB(box, b3Vec3_zero, b3Vec3_zero, min, max));
        assertEquals(0.0f, min[0]);
        assertEquals(0.0f, max[0]);
        assertFalse(b3RayCastAABB(box, new b3Vec3(5, 0, 0), new b3Vec3(5, 0, 0), min, max));
    }

    private static void specialAtan2(float y, float x) {
        float approximation = b3Atan2(y, x);
        assertTrue(b3IsValidFloat(approximation));
        ensureSmall(approximation - (float) Math.atan2(y, x), ATAN_TOL);
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }

    private static void ensureSmall(float value, float tolerance) {
        assertTrue(Math.abs(value) <= tolerance, "value=" + value + ", tolerance=" + tolerance);
    }
}
