package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3AABB_Contains;
import static org.ngengine.box3d4j.B3.b3AABB_Overlaps;
import static org.ngengine.box3d4j.B3.b3CollideHulls;
import static org.ngengine.box3d4j.B3.b3ComputeHullAABB;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3IsValidAABB;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RayCastAABB;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of every path enabled by the pinned single-precision test_collision.c.
 */
final class CollisionUpstreamTest {
    private static final float EPSILON = 0.001f;

    @Test
    void aabbValidityOverlapAndContainmentMatchUpstream() {
        b3AABB a = new b3AABB(new b3Vec3(-1.0f, -1.0f, -1.0f),
                new b3Vec3(-2.0f, -2.0f, -2.0f));
        assertFalse(b3IsValidAABB(a));
        a.upperBound = new b3Vec3(1.0f, 1.0f, 0.0f);
        assertTrue(b3IsValidAABB(a));
        b3AABB b = new b3AABB(new b3Vec3(2.0f, 2.0f, 0.0f),
                new b3Vec3(4.0f, 4.0f, 0.0f));
        assertFalse(b3AABB_Overlaps(a, b));
        assertFalse(b3AABB_Contains(a, b));
    }

    @Test
    void allTwelveAabbRayCasesMatchUpstream() {
        checkRay(new b3AABB(new b3Vec3(-1, -1, -1), new b3Vec3(1, 1, 1)),
                new b3Vec3(-2, 0, 0), new b3Vec3(2, 0, 0), true, 0.25f, 0.75f);
        checkRay(new b3AABB(new b3Vec3(-1, -1, -1), new b3Vec3(1, 1, 1)),
                new b3Vec3(0, 0, 0), new b3Vec3(2, 0, 0), true, 0.0f, 0.5f);
        checkRay(new b3AABB(new b3Vec3(-1, -1, -1), new b3Vec3(1, 1, 1)),
                new b3Vec3(-2, 0, 0), new b3Vec3(0, 0, 0), true, 0.5f, 1.0f);
        checkRay(new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(2, 2, 2)),
                new b3Vec3(-1, 0, 0), new b3Vec3(1, 0, 0), true, 0.0f, 1.0f);
        checkMiss(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(-1, 2, 0.5f), new b3Vec3(2, 2, 0.5f));
        checkMiss(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(-1, 2, 0.5f), new b3Vec3(2, 2, 0.5f));
        checkRay(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(-1, 0.5f, 0.5f), new b3Vec3(2, 0.5f, 0.5f),
                true, 1.0f / 3.0f, 2.0f / 3.0f);
        checkRay(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(0.5f, 0.5f, 0.5f), new b3Vec3(0.5f, 0.5f, 0.5f), true, 0.0f, 0.0f);
        checkMiss(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(2, 2, 2), new b3Vec3(2, 2, 2));
        checkMiss(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(-1, 0.5f, 0.5f), new b3Vec3(-2, 0.5f, 0.5f));
        checkRay(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(-1, -1, -1), new b3Vec3(2, 2, 2),
                true, 1.0f / 3.0f, 2.0f / 3.0f);
        checkRay(new b3AABB(new b3Vec3(), new b3Vec3(1, 1, 1)),
                new b3Vec3(-1, 0, 0.5f), new b3Vec3(2, 0, 0.5f),
                true, 1.0f / 3.0f, 2.0f / 3.0f);
    }

    @Test
    void overlappingCubeManifoldMatchesTheEnabledLargeWorldOriginCase() {
        b3HullData boxA = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
        b3HullData boxB = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
        b3WorldTransform transformA = b3WorldTransform_identity;
        b3WorldTransform transformB = new b3WorldTransform(
                b3OffsetPos(b3Pos_zero, new b3Vec3(0.9f, 0.0f, 0.0f)), b3Quat_identity);
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3CollideHulls(manifold, 8, boxA, boxB,
                b3InvMulWorldTransforms(transformA, transformB), new b3SATCache());
        assertEquals(4, manifold.pointCount);
        for (int i = 0; i < manifold.pointCount; ++i) {
            assertEquals(-0.1f, manifold.points[i].separation, 0.01f);
        }
    }

    @Test
    void originHullBoundsMatchTheEnabledFatAabbCase() {
        // In the single-precision build the far-coordinate branch is compiled out. With extra=0,
        // the internal b3ComputeFatShapeAABB path is exactly the public hull AABB calculation.
        b3AABB aabb = b3ComputeHullAABB(b3MakeBoxHull(0.5f, 0.5f, 0.5f).base, b3Transform_identity);
        float floatEpsilon = Math.ulp(1.0f);
        assertVec(new b3Vec3(-0.5f, -0.5f, -0.5f), aabb.lowerBound, floatEpsilon);
        assertVec(new b3Vec3(0.5f, 0.5f, 0.5f), aabb.upperBound, floatEpsilon);
    }

    private static void checkRay(b3AABB aabb, b3Vec3 start, b3Vec3 end,
            boolean expectedHit, float expectedMin, float expectedMax) {
        float[] min = new float[1];
        float[] max = new float[1];
        assertEquals(expectedHit, b3RayCastAABB(aabb, start, end, min, max));
        assertEquals(expectedMin, min[0], EPSILON);
        assertEquals(expectedMax, max[0], EPSILON);
    }

    private static void checkMiss(b3AABB aabb, b3Vec3 start, b3Vec3 end) {
        assertFalse(b3RayCastAABB(aabb, start, end, new float[1], new float[1]));
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance);
        assertEquals(expected.y, actual.y, tolerance);
        assertEquals(expected.z, actual.z, tolerance);
    }
}
