package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CloneHull;
import static org.ngengine.box3d4j.B3.b3CompareHullData;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of all enabled subtests in the pinned upstream test_hull.c.
 */
final class HullUpstreamTest {
    private static final float FLOAT_EPSILON = Math.ulp(1.0f);
    private static final b3Vec3[] CUBE_CORNERS = {
            new b3Vec3(1, 1, 1), new b3Vec3(-1, 1, 1),
            new b3Vec3(-1, -1, 1), new b3Vec3(1, -1, 1),
            new b3Vec3(1, 1, -1), new b3Vec3(-1, 1, -1),
            new b3Vec3(-1, -1, -1), new b3Vec3(1, -1, -1)
    };

    @Test
    void createHullCubeTest() {
        b3HullData hull = b3CreateHull(CUBE_CORNERS, 8, 8);
        b3HullData reference = b3MakeBoxHull(1, 1, 1).base;
        try {
            assertNotNull(hull);
            assertEquals(8, hull.vertexCount);
            assertEquals(24, hull.edgeCount);
            assertEquals(6, hull.faceCount);
            assertEuler(hull);
            assertEquals(reference.volume, hull.volume, 1e-4f);
            assertEquals(reference.surfaceArea, hull.surfaceArea, 1e-4f);
            assertEquals(reference.innerRadius, hull.innerRadius, FLOAT_EPSILON);
            assertVec(reference.center, hull.center, 1e-5f);
            assertVec(new b3Vec3(-1, -1, -1), hull.aabb.lowerBound, FLOAT_EPSILON);
            assertVec(new b3Vec3(1, 1, 1), hull.aabb.upperBound, FLOAT_EPSILON);
            assertMatrix(reference.centralInertia, hull.centralInertia, 1e-4f);
        } finally {
            b3DestroyHull(hull);
        }
    }

    @Test
    void createHullTetrahedronTest() {
        b3Vec3[] points = { new b3Vec3(), new b3Vec3(1, 0, 0),
                new b3Vec3(0, 1, 0), new b3Vec3(0, 0, 1) };
        b3HullData hull = b3CreateHull(points, 4, 4);
        try {
            assertNotNull(hull);
            assertEquals(4, hull.vertexCount);
            assertEquals(12, hull.edgeCount);
            assertEquals(4, hull.faceCount);
            assertEuler(hull);
            assertEquals(1.0f / 6.0f, hull.volume, 1e-5f);
            assertEquals(1.5f + 0.5f * (float) Math.sqrt(3.0),
                    hull.surfaceArea, 1e-5f);
            assertEquals(0.25f / (float) Math.sqrt(3.0), hull.innerRadius, 1e-5f);
            assertVec(new b3Vec3(0.25f, 0.25f, 0.25f), hull.center, 1e-5f);
            assertVec(b3Vec3_zero, hull.aabb.lowerBound, FLOAT_EPSILON);
            assertVec(b3Vec3_one, hull.aabb.upperBound, FLOAT_EPSILON);
        } finally {
            b3DestroyHull(hull);
        }
    }

    @Test
    void createHullDeterminismTest() {
        b3HullData first = b3CreateHull(CUBE_CORNERS, 8, 8);
        b3HullData second = b3CreateHull(CUBE_CORNERS, 8, 8);
        try {
            assertNotNull(first);
            assertNotNull(second);
            assertEquals(first.byteCount, second.byteCount);
            assertNotEquals(0, first.hash);
            assertEquals(first.hash, second.hash);
            assertTrue(b3CompareHullData(first, second));
        } finally {
            b3DestroyHull(first);
            b3DestroyHull(second);
        }
    }

    @Test
    void createHullMaxVertexTest() {
        int sphereN = 6;
        b3Vec3[] points = new b3Vec3[sphereN * sphereN];
        int index = 0;
        for (int i = 0; i < sphereN; ++i) {
            float theta = B3_PI * i / (sphereN - 1);
            for (int j = 0; j < sphereN; ++j) {
                float phi = 2.0f * B3_PI * j / sphereN;
                points[index++] = new b3Vec3(
                        (float) Math.sin(theta) * (float) Math.cos(phi),
                        (float) Math.sin(theta) * (float) Math.sin(phi),
                        (float) Math.cos(theta));
            }
        }
        b3HullData capped = b3CreateHull(points, points.length, 8);
        b3HullData belowFloor = b3CreateHull(points, points.length, 1);
        b3HullData aboveCeiling = b3CreateHull(points, points.length, 1000);
        try {
            assertNotNull(capped);
            assertTrue(capped.vertexCount <= 8);
            assertNotNull(belowFloor);
            assertTrue(belowFloor.vertexCount >= 4 && belowFloor.vertexCount <= 255);
            assertNotNull(aboveCeiling);
            assertTrue(aboveCeiling.vertexCount >= 4 && aboveCeiling.vertexCount <= 255);
        } finally {
            b3DestroyHull(capped);
            b3DestroyHull(belowFloor);
            b3DestroyHull(aboveCeiling);
        }
    }

    @Test
    void createHullRedundantInputTest() {
        b3Vec3[] points = {
                new b3Vec3(1, 1, 1), new b3Vec3(-1, 1, 1),
                new b3Vec3(-1, -1, 1), new b3Vec3(1, -1, 1),
                new b3Vec3(1, 1, -1), new b3Vec3(-1, 1, -1),
                new b3Vec3(-1, -1, -1), new b3Vec3(1, -1, -1),
                new b3Vec3(1, 1, 1), new b3Vec3(1, 1, 1),
                new b3Vec3(), new b3Vec3(0.5f, 0, 0),
                new b3Vec3(0, 0.5f, 0), new b3Vec3(0, 0, 0.5f),
                new b3Vec3(-0.5f, 0, 0), new b3Vec3(0, -0.5f, 0),
                new b3Vec3(0, 0, -0.5f), new b3Vec3(0.25f, 0.25f, 0.25f),
                new b3Vec3(-0.25f, -0.25f, -0.25f), new b3Vec3(0.5f, 0.5f, 0.5f)
        };
        b3HullData hull = b3CreateHull(points, 20, 8);
        b3HullData reference = b3MakeBoxHull(1, 1, 1).base;
        try {
            assertNotNull(hull);
            assertEquals(8, hull.vertexCount);
            assertEquals(24, hull.edgeCount);
            assertEquals(6, hull.faceCount);
            assertEquals(reference.volume, hull.volume, 1e-4f);
            assertEquals(reference.surfaceArea, hull.surfaceArea, 1e-4f);
            assertEquals(reference.innerRadius, hull.innerRadius, FLOAT_EPSILON);
            assertVec(reference.center, hull.center, 1e-5f);
            assertVec(new b3Vec3(-1, -1, -1), hull.aabb.lowerBound, FLOAT_EPSILON);
            assertVec(new b3Vec3(1, 1, 1), hull.aabb.upperBound, FLOAT_EPSILON);
        } finally {
            b3DestroyHull(hull);
        }
    }

    @Test
    void createHullCloneTest() {
        b3HullData original = b3CreateHull(CUBE_CORNERS, 8, 8);
        b3HullData clone = b3CloneHull(original);
        try {
            assertNotNull(original);
            assertNotNull(clone);
            assertEquals(original.byteCount, clone.byteCount);
            assertTrue(b3CompareHullData(original, clone));
        } finally {
            b3DestroyHull(clone);
            b3DestroyHull(original);
        }
    }

    @Test
    void createHullCylinderTest() {
        float height = 2.0f;
        float radius = 1.0f;
        int sides = 8;
        float yOffset = 0.0f;
        b3HullData hull = b3CreateCylinder(height, radius, yOffset, sides);
        try {
            assertNotNull(hull);
            assertEquals(2 * sides, hull.vertexCount);
            assertEquals(6 * sides, hull.edgeCount);
            assertEquals(sides + 2, hull.faceCount);
            float halfAngle = B3_PI / sides;
            float capArea = sides * 0.5f * radius * radius *
                    (float) Math.sin(2.0f * halfAngle);
            float chordLength = 2.0f * radius * (float) Math.sin(halfAngle);
            float lateralArea = sides * chordLength * height;
            float expectedVolume = capArea * height;
            float expectedArea = 2.0f * capArea + lateralArea;
            assertEquals(0.0f, (hull.volume - expectedVolume) / expectedVolume, 1e-4f);
            assertEquals(0.0f, (hull.surfaceArea - expectedArea) / expectedArea, 1e-4f);
            assertEquals(radius * (float) Math.cos(halfAngle), hull.innerRadius, 1e-5f);
            assertVec(new b3Vec3(0, yOffset + 0.5f * height, 0), hull.center, 1e-5f);
            assertVec(new b3Vec3(-radius, yOffset, -radius), hull.aabb.lowerBound,
                    FLOAT_EPSILON);
            assertVec(new b3Vec3(radius, yOffset + height, radius), hull.aabb.upperBound,
                    FLOAT_EPSILON);
        } finally {
            b3DestroyHull(hull);
        }
    }

    @Test
    void createHullSphereReductionTest() {
        b3Vec3[] points = fillSphereSample(64, 12345);
        b3HullData hull = b3CreateHull(points, 64, 20);
        try {
            assertNotNull(hull);
            assertTrue(hull.vertexCount >= 4 && hull.vertexCount <= 20);
            assertEuler(hull);
        } finally {
            b3DestroyHull(hull);
        }
    }

    @Test
    void createHullSphereStressTest() {
        int[] seeds = { 12345, 1, 0xdeadbeef, 0xcafef00d };
        int[] caps = { 16, 24, 32, 40 };
        for (int seed : seeds) {
            b3Vec3[] points = fillSphereSample(512, seed);
            for (int cap : caps) {
                b3HullData hull = b3CreateHull(points, points.length, cap);
                try {
                    String context = "seed=" + Integer.toUnsignedString(seed) +
                            " cap=" + cap;
                    assertNotNull(hull, context);
                    assertTrue(hull.vertexCount >= 4 && hull.vertexCount <= cap, context);
                    assertEuler(hull);
                    assertTrue(hull.faceCount >= 4, context);
                } finally {
                    b3DestroyHull(hull);
                }
            }
        }
    }

    @Test
    void createHullMergeChurnStressTest() {
        int count = 4096;
        for (int seed : new int[] { 12345, 0xdeadbeef }) {
            b3Vec3[] points = fillCubeSample(count, seed);
            for (int corner = 0; corner < 8; ++corner) {
                points[count - 8 + corner].set((corner & 1) != 0 ? 1 : -1,
                        (corner & 2) != 0 ? 1 : -1,
                        (corner & 4) != 0 ? 1 : -1);
            }
            b3HullData hull = b3CreateHull(points, count, 64);
            try {
                assertNotNull(hull, "seed=" + Integer.toUnsignedString(seed));
                assertEquals(8, hull.vertexCount);
                assertEquals(24, hull.edgeCount);
                assertEquals(6, hull.faceCount);
            } finally {
                b3DestroyHull(hull);
            }
        }
    }

    @Test
    void createHullDegenerateTest() {
        b3Vec3[] collinear = new b3Vec3[8];
        for (int i = 0; i < collinear.length; ++i) {
            collinear[i] = new b3Vec3(i, 0, 0);
        }
        assertNull(b3CreateHull(collinear, 0, 8));
        assertNull(b3CreateHull(collinear, 3, 8));

        b3Vec3[] coincident = new b3Vec3[8];
        for (int i = 0; i < coincident.length; ++i) {
            coincident[i] = new b3Vec3(1, 2, 3);
        }
        assertNull(b3CreateHull(coincident, 8, 8));
        assertNull(b3CreateHull(collinear, 8, 8));
        b3Vec3[] coplanar = {
                new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(0, 1, 0),
                new b3Vec3(1, 1, 0), new b3Vec3(2, 0.5f, 0),
                new b3Vec3(0.5f, 2, 0)
        };
        assertNull(b3CreateHull(coplanar, 6, 8));
    }

    private static b3Vec3[] fillSphereSample(int count, int seed) {
        b3Vec3[] points = new b3Vec3[count];
        for (int i = 0; i < count; ++i) {
            float[] random = new float[3];
            for (int k = 0; k < 3; ++k) {
                seed ^= seed << 13;
                seed ^= seed >>> 17;
                seed ^= seed << 5;
                random[k] = (seed & 32767) / 32767.0f;
            }
            float angle2 = 2.0f * B3_PI * random[1];
            float angle3 = 2.0f * B3_PI * random[2];
            float sqrtOneMinus = (float) Math.sqrt(1.0f - random[0]);
            float sqrt = (float) Math.sqrt(random[0]);
            points[i] = new b3Vec3(sqrtOneMinus * (float) Math.sin(angle2),
                    sqrtOneMinus * (float) Math.cos(angle2), sqrt * (float) Math.sin(angle3));
        }
        return points;
    }

    private static b3Vec3[] fillCubeSample(int count, int seed) {
        b3Vec3[] points = new b3Vec3[count];
        for (int i = 0; i < count; ++i) {
            float[] value = new float[3];
            for (int k = 0; k < 3; ++k) {
                seed ^= seed << 13;
                seed ^= seed >>> 17;
                seed ^= seed << 5;
                value[k] = 2.0f * ((seed & 32767) / 32767.0f) - 1.0f;
            }
            points[i] = new b3Vec3(value[0], value[1], value[2]);
        }
        return points;
    }

    private static void assertEuler(b3HullData hull) {
        assertEquals(2, hull.vertexCount - hull.edgeCount / 2 + hull.faceCount);
    }

    private static void assertMatrix(b3Matrix3 expected, b3Matrix3 actual,
            float tolerance) {
        assertVec(expected.cx, actual.cx, tolerance);
        assertVec(expected.cy, actual.cy, tolerance);
        assertVec(expected.cz, actual.cz, tolerance);
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }
}
