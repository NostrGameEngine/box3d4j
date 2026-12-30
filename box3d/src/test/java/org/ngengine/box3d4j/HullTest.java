package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HULL_VERSION;
import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CloneHull;
import static org.ngengine.box3d4j.B3.b3ComputeHullMass;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3FindHullSupportFace;
import static org.ngengine.box3d4j.B3.b3FindHullSupportVertex;
import static org.ngengine.box3d4j.B3.b3IsNormalizedQuat;
import static org.ngengine.box3d4j.B3.b3IsValidHull;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeScaledBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RayCastHull;
import static org.ngengine.box3d4j.B3.b3ScaleBox;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Fixed-topology hull checks translated from upstream test_hull.c.
 */
final class HullTest {
    private static final b3Vec3[] CUBE = {
            new b3Vec3(1, 1, 1), new b3Vec3(-1, 1, 1), new b3Vec3(-1, -1, 1), new b3Vec3(1, -1, 1),
            new b3Vec3(1, 1, -1), new b3Vec3(-1, 1, -1), new b3Vec3(-1, -1, -1), new b3Vec3(1, -1, -1)
    };

    @Test
    void genericQuickHullBuildsCubeAndTetrahedron() {
        b3HullData cube = b3CreateHull(CUBE, CUBE.length, 8);
        assertNotNull(cube);
        assertTrue(b3IsValidHull(cube));
        assertEquals(8, cube.vertexCount);
        assertEquals(24, cube.edgeCount);
        assertEquals(6, cube.faceCount);
        assertEquals(8.0f, cube.volume, 1e-4f);
        assertEquals(24.0f, cube.surfaceArea, 1e-4f);
        assertEquals(1.0f, cube.innerRadius, Math.ulp(1.0f));

        b3Vec3[] tetraPoints = { new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(0, 1, 0),
                new b3Vec3(0, 0, 1) };
        b3HullData tetra = b3CreateHull(tetraPoints, tetraPoints.length, 4);
        assertNotNull(tetra);
        assertTrue(b3IsValidHull(tetra));
        assertEquals(4, tetra.vertexCount);
        assertEquals(12, tetra.edgeCount);
        assertEquals(4, tetra.faceCount);
        assertEquals(1.0f / 6.0f, tetra.volume, 1e-5f);
        assertEquals(1.5f + 0.5f * (float) Math.sqrt(3.0), tetra.surfaceArea, 1e-5f);
        assertEquals(0.25f / (float) Math.sqrt(3.0), tetra.innerRadius, 1e-5f);
        assertVec(new b3Vec3(0.25f, 0.25f, 0.25f), tetra.center, 1e-5f);
    }

    @Test
    void quickHullIsDeterministicRejectsDegeneracyAndHonorsVertexCap() {
        b3HullData first = b3CreateHull(CUBE, CUBE.length, 8);
        b3HullData second = b3CreateHull(CUBE, CUBE.length, 8);
        assertNotNull(first);
        assertNotNull(second);
        assertEquals(first.byteCount, second.byteCount);
        assertEquals(first.hash, second.hash);

        assertNull(b3CreateHull(new b3Vec3[] { new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(2, 0, 0),
                new b3Vec3(3, 0, 0) }, 4, 8));
        assertNull(b3CreateHull(new b3Vec3[] { new b3Vec3(), new b3Vec3(1, 0, 0), new b3Vec3(0, 1, 0),
                new b3Vec3(1, 1, 0) }, 4, 8));

        b3Vec3[] sphere = new b3Vec3[36];
        int index = 0;
        for (int i = 0; i < 6; ++i) {
            float theta = B3_PI * i / 5.0f;
            for (int j = 0; j < 6; ++j) {
                float phi = 2.0f * B3_PI * j / 6.0f;
                sphere[index++] = new b3Vec3((float) Math.sin(theta) * (float) Math.cos(phi),
                        (float) Math.sin(theta) * (float) Math.sin(phi), (float) Math.cos(theta));
            }
        }
        b3HullData capped = b3CreateHull(sphere, sphere.length, 8);
        assertNotNull(capped);
        assertTrue(capped.vertexCount <= 8);
        assertTrue(b3IsValidHull(capped));
    }

    @Test
    void quickHullHandlesRedundantPointsCylinderAndConflictChurn() {
        b3Vec3[] redundant = new b3Vec3[20];
        for (int i = 0; i < CUBE.length; ++i) {
            redundant[i] = CUBE[i].copy();
        }
        redundant[8] = CUBE[0].copy();
        redundant[9] = CUBE[0].copy();
        b3Vec3[] interior = { new b3Vec3(), new b3Vec3(0.5f, 0, 0), new b3Vec3(0, 0.5f, 0),
                new b3Vec3(0, 0, 0.5f), new b3Vec3(-0.5f, 0, 0), new b3Vec3(0, -0.5f, 0),
                new b3Vec3(0, 0, -0.5f), new b3Vec3(0.25f, 0.25f, 0.25f),
                new b3Vec3(-0.25f, -0.25f, -0.25f), new b3Vec3(0.5f, 0.5f, 0.5f) };
        System.arraycopy(interior, 0, redundant, 10, interior.length);
        b3HullData redundantHull = b3CreateHull(redundant, redundant.length, 8);
        assertNotNull(redundantHull);
        assertEquals(8, redundantHull.vertexCount);
        assertEquals(24, redundantHull.edgeCount);
        assertEquals(6, redundantHull.faceCount);

        b3HullData cylinder = b3CreateCylinder(2, 1, 0, 8);
        assertNotNull(cylinder);
        assertEquals(16, cylinder.vertexCount);
        assertEquals(48, cylinder.edgeCount);
        assertEquals(10, cylinder.faceCount);
        float halfAngle = B3_PI / 8.0f;
        float capArea = 8.0f * 0.5f * (float) Math.sin(2.0f * halfAngle);
        float expectedVolume = 2.0f * capArea;
        float expectedArea = 2.0f * capArea + 8.0f * (2.0f * (float) Math.sin(halfAngle)) * 2.0f;
        assertEquals(expectedVolume, cylinder.volume, 1e-4f * expectedVolume);
        assertEquals(expectedArea, cylinder.surfaceArea, 1e-4f * expectedArea);
        assertEquals((float) Math.cos(halfAngle), cylinder.innerRadius, 1e-5f);

        for (int seed : new int[] { 12345, 1, 0xdeadbeef, 0xcafef00d }) {
            b3Vec3[] points = sphereSample(512, seed);
            for (int cap : new int[] { 16, 24, 32, 40 }) {
                b3HullData hull = b3CreateHull(points, points.length, cap);
                assertNotNull(hull, "seed=" + Integer.toUnsignedString(seed) + " cap=" + cap);
                assertTrue(hull.vertexCount >= 4 && hull.vertexCount <= cap);
                assertTrue(b3IsValidHull(hull));
            }
        }
    }

    @Test
    void boxHasValidHalfEdgeTopologyAndAnalyticProperties() {
        b3HullData hull = b3MakeBoxHull(1.0f, 2.0f, 3.0f).base;
        assertTrue(b3IsValidHull(hull));
        assertEquals(B3_HULL_VERSION, hull.version);
        assertEquals(696, hull.byteCount);
        assertNotEquals(0, hull.hash);
        assertEquals(8, hull.vertexCount);
        assertEquals(24, hull.edgeCount);
        assertEquals(6, hull.faceCount);
        assertEquals(88.0f, hull.surfaceArea);
        assertEquals(48.0f, hull.volume);
        assertEquals(1.0f, hull.innerRadius);
        assertVec(b3Vec3_zero, hull.center, 0.0f);
        assertVec(new b3Vec3(-1, -2, -3), hull.aabb.lowerBound, 0.0f);
        assertVec(new b3Vec3(1, 2, 3), hull.aabb.upperBound, 0.0f);

        assertEquals(0, b3FindHullSupportVertex(hull, b3Vec3_one));
        assertEquals(1, b3FindHullSupportFace(hull, b3Vec3_axisX));
        assertEquals(2, b3FindHullSupportFace(hull, b3Neg(b3Vec3_axisY)));
    }

    @Test
    void transformedBoxMassAabbAndRayCastFollowUpstreamSemantics() {
        b3Quat q = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.37f);
        b3Transform transform = new b3Transform(new b3Vec3(4, -2, 1), q);
        b3HullData hull = b3MakeTransformedBoxHull(1, 2, 3, transform).base;
        assertTrue(b3IsValidHull(hull));
        assertVec(transform.p, hull.center, 0.0f);

        b3MassData mass = b3ComputeHullMass(hull, 2.5f);
        assertEquals(120.0f, mass.mass);
        assertVec(transform.p, mass.center, 0.0f);

        b3RayCastInput ray = new b3RayCastInput(new b3Vec3(-10, -2, 1), new b3Vec3(20, 0, 0), 1.0f);
        b3CastOutput output = b3RayCastHull(hull, ray);
        assertTrue(output.hit);
        assertTrue(output.fraction > 0.0f && output.fraction < 1.0f);
        assertEquals(1.0f, b3Length(output.normal), 8.0f * Math.ulp(1.0f));

        b3CastOutput inside = b3RayCastHull(hull,
                new b3RayCastInput(transform.p, new b3Vec3(1, 0, 0), 1.0f));
        assertTrue(inside.hit);
        assertEquals(0.0f, inside.fraction);
        assertVec(transform.p, inside.point, 0.0f);

        b3HullData clone = b3CloneHull(hull);
        assertNotSame(hull, clone);
        assertNotSame(hull.points, clone.points);
        assertVec(hull.points[0], clone.points[0], 0.0f);
        clone.points[0].x += 1.0f;
        assertNotEquals(hull.points[0].x, clone.points[0].x);
    }

    @Test
    void boxDimensionsAreClampedAndScalingMutatesCStyleOutputs() {
        float min = 0.2f * B3_LINEAR_SLOP();
        b3HullData clamped = b3MakeBoxHull(-1, 0, 2).base;
        assertEquals(min, clamped.innerRadius);
        assertTrue(b3IsValidHull(clamped));

        b3Vec3 halfWidths = new b3Vec3(1, 2, 3);
        b3Transform transform = new b3Transform(new b3Vec3(1, 2, 3), b3Quat_identity);
        b3ScaleBox(halfWidths, transform, new b3Vec3(-2, 3, 0.5f), 0.02f);
        assertVec(new b3Vec3(2, 6, 1.5f), halfWidths, 0.0f);
        assertVec(new b3Vec3(-2, 6, 1.5f), transform.p, 0.0f);
        assertTrue(b3IsNormalizedQuat(transform.q));
        assertTrue(b3IsValidHull(b3MakeScaledBoxHull(new b3Vec3(1, 2, 3),
                new b3Transform(new b3Vec3(1, 2, 3), b3Quat_identity), new b3Vec3(-2, 3, 0.5f)).base));
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }

    private static b3Vec3[] sphereSample(int count, int seed) {
        b3Vec3[] points = new b3Vec3[count];
        for (int i = 0; i < count; ++i) {
            float[] u = new float[3];
            for (int k = 0; k < 3; ++k) {
                seed ^= seed << 13;
                seed ^= seed >>> 17;
                seed ^= seed << 5;
                u[k] = (seed & 32767) / 32767.0f;
            }
            float u2 = 2.0f * B3_PI * u[1];
            float u3 = 2.0f * B3_PI * u[2];
            float sqrt1MinusU1 = (float) Math.sqrt(1.0f - u[0]);
            float sqrtU1 = (float) Math.sqrt(u[0]);
            points[i] = new b3Vec3(sqrt1MinusU1 * (float) Math.sin(u2),
                    sqrt1MinusU1 * (float) Math.cos(u2), sqrtU1 * (float) Math.sin(u3));
        }
        return points;
    }
}
