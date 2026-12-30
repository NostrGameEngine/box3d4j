package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3ComputeCapsuleAABB;
import static org.ngengine.box3d4j.B3.b3ComputeCapsuleMass;
import static org.ngengine.box3d4j.B3.b3ComputeHullAABB;
import static org.ngengine.box3d4j.B3.b3ComputeHullMass;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3ComputeSphereAABB;
import static org.ngengine.box3d4j.B3.b3ComputeSphereMass;
import static org.ngengine.box3d4j.B3.b3Cos;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3Distance;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3PointToSegmentDistance;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RayCastCapsule;
import static org.ngengine.box3d4j.B3.b3RayCastHull;
import static org.ngengine.box3d4j.B3.b3RayCastSphere;
import static org.ngengine.box3d4j.B3.b3Sin;
import static org.ngengine.box3d4j.B3.b3SubMM;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Sphere/capsule slice translated from upstream test_shape.c.
 */
final class SphereCapsuleTest {
    private static final float EPSILON = Math.ulp(1.0f);

    @Test
    void massAndAabbMatchAnalyticUpstreamChecks() {
        b3Sphere sphere = new b3Sphere(new b3Vec3(1.0f, 0.0f, 0.0f), 1.0f);
        b3MassData sphereMass = b3ComputeSphereMass(sphere, 1.0f);
        float mass = 4.0f / 3.0f * B3_PI;
        assertEquals(mass, sphereMass.mass, EPSILON);
        assertVec(sphere.center, sphereMass.center, 0.0f);
        float inertia = 0.4f * mass;
        assertEquals(inertia, sphereMass.inertia.cx.x, EPSILON);
        assertEquals(inertia, sphereMass.inertia.cy.y, EPSILON);
        assertEquals(inertia, sphereMass.inertia.cz.z, EPSILON);

        b3Capsule capsule = new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f), new b3Vec3(1.0f, 0.0f, 0.0f), 1.0f);
        b3MassData capsuleMass = b3ComputeCapsuleMass(capsule, 1.0f);
        assertEquals(2.0f * B3_PI + 4.0f / 3.0f * B3_PI, capsuleMass.mass, 4.0f * EPSILON);
        assertVec(b3Vec3_zero, capsuleMass.center, 0.0f);
        assertTrue(capsuleMass.inertia.cx.x < capsuleMass.inertia.cy.y);
        assertEquals(capsuleMass.inertia.cy.y, capsuleMass.inertia.cz.z, 32.0f * EPSILON);

        float radius = capsule.radius;
        float length = b3Distance(capsule.center1, capsule.center2);
        b3MassData upper = b3ComputeHullMass(
                b3MakeBoxHull(radius + 0.5f * length, radius, radius).base, 1.0f);
        final int n = 4;
        b3Vec3[] points = b3Vec3.array(2 * n * n);
        float angleStep = B3_PI / (n - 1.0f);
        float angle1 = -0.5f * B3_PI;
        int pointIndex = 0;
        for (int i = 0; i < n; ++i) {
            float sin1 = b3Sin(angle1);
            float cos1 = b3Cos(angle1);
            float angle2 = -0.5f * B3_PI;
            for (int j = 0; j < n; ++j) {
                points[pointIndex++] = new b3Vec3(1.0f + radius * cos1,
                        radius * sin1 * b3Cos(angle2), radius * sin1 * b3Sin(angle2));
                angle2 += angleStep;
            }
            angle1 += angleStep;
        }
        angle1 = 0.5f * B3_PI;
        for (int i = 0; i < n; ++i) {
            float sin1 = b3Sin(angle1);
            float cos1 = b3Cos(angle1);
            float angle2 = -0.5f * B3_PI;
            for (int j = 0; j < n; ++j) {
                points[pointIndex++] = new b3Vec3(-1.0f + radius * cos1,
                        radius * sin1 * b3Cos(angle2), radius * sin1 * b3Sin(angle2));
                angle2 += angleStep;
            }
            angle1 += angleStep;
        }
        assertEquals(points.length, pointIndex);
        b3HullData approximateCapsule = b3CreateHull(points, points.length, points.length);
        assertNotNull(approximateCapsule);
        try {
            b3MassData lower = b3ComputeHullMass(approximateCapsule, 1.0f);
            assertTrue(lower.mass < capsuleMass.mass && capsuleMass.mass < upper.mass);
            assertTrue(lower.inertia.cx.x < capsuleMass.inertia.cx.x
                    && capsuleMass.inertia.cx.x < upper.inertia.cx.x);
            assertTrue(lower.inertia.cy.y < capsuleMass.inertia.cy.y
                    && capsuleMass.inertia.cy.y < upper.inertia.cy.y);
            assertTrue(lower.inertia.cz.z < capsuleMass.inertia.cz.z
                    && capsuleMass.inertia.cz.z < upper.inertia.cz.z);
        } finally {
            b3DestroyHull(approximateCapsule);
        }

        b3AABB sphereBox = b3ComputeSphereAABB(sphere, b3Transform_identity);
        assertVec(new b3Vec3(0.0f, -1.0f, -1.0f), sphereBox.lowerBound, EPSILON);
        assertVec(new b3Vec3(2.0f, 1.0f, 1.0f), sphereBox.upperBound, EPSILON);
        b3AABB capsuleBox = b3ComputeCapsuleAABB(capsule, b3Transform_identity);
        assertVec(new b3Vec3(-2.0f, -1.0f, -1.0f), capsuleBox.lowerBound, EPSILON);
        assertVec(new b3Vec3(2.0f, 1.0f, 1.0f), capsuleBox.upperBound, EPSILON);
    }

    /**
     * Direct remainder of upstream ShapeMassTest and ShapeAABBTest.
     */
    @Test
    void hullMassTransformsAndAabbMatchAnalyticUpstreamChecks() {
        b3BoxHull unitBox = b3MakeBoxHull(1.0f, 1.0f, 1.0f);
        b3MassData unitMass = b3ComputeHullMass(unitBox.base, 1.0f);
        float expectedMass = 8.0f;
        float expectedInertia = expectedMass * 8.0f / 12.0f;
        assertEquals(expectedMass, unitMass.mass, EPSILON);
        assertVec(b3Vec3_zero, unitMass.center, EPSILON);
        assertEquals(expectedInertia, unitMass.inertia.cx.x, 2.0f * EPSILON);
        assertEquals(expectedInertia, unitMass.inertia.cy.y, 2.0f * EPSILON);
        assertEquals(expectedInertia, unitMass.inertia.cz.z, 2.0f * EPSILON);

        b3Vec3 halfWidths = new b3Vec3(0.25f, 0.5f, 0.3f);
        b3Vec3 offset = new b3Vec3(0.4f, -0.7f, 0.1f);
        b3BoxHull local = b3MakeBoxHull(halfWidths.x, halfWidths.y, halfWidths.z);
        b3BoxHull translated = b3MakeTransformedBoxHull(halfWidths.x, halfWidths.y,
                halfWidths.z, new b3Transform(offset, b3Quat_identity));
        assertEquivalentHullMass(local, translated, offset);

        b3Quat rotation = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, b3Vec3_axisZ);
        b3BoxHull rotated = b3MakeTransformedBoxHull(halfWidths.x, halfWidths.y,
                halfWidths.z, new b3Transform(b3Vec3_zero, rotation));
        b3BoxHull permuted = b3MakeBoxHull(0.25f, 0.3f, 0.5f);
        assertEquivalentHullMass(permuted, rotated, b3Vec3_zero);

        b3BoxHull transformed = b3MakeTransformedBoxHull(halfWidths.x, halfWidths.y,
                halfWidths.z, new b3Transform(offset, rotation));
        assertEquivalentHullMass(permuted, transformed, offset);

        b3AABB hullBox = b3ComputeHullAABB(unitBox.base, b3Transform_identity);
        assertVec(new b3Vec3(-1.0f, -1.0f, -1.0f), hullBox.lowerBound, EPSILON);
        assertVec(new b3Vec3(1.0f, 1.0f, 1.0f), hullBox.upperBound, EPSILON);
    }

    /**
     * Direct port of upstream RayCastShapeTest.
     */
    @Test
    void aggregateShapeRayCastMatchesUpstreamFractions() {
        b3RayCastInput input = ray(-4, 0, 0, 8, 0, 0, 1);
        assertHit(b3RayCastSphere(new b3Sphere(new b3Vec3(1, 0, 0), 1), input),
                new b3Vec3(0, 0, 0), new b3Vec3(-1, 0, 0), 0.5f, EPSILON);
        assertHit(b3RayCastCapsule(new b3Capsule(new b3Vec3(-1, 0, 0),
                new b3Vec3(1, 0, 0), 1), input),
                new b3Vec3(-2, 0, 0), new b3Vec3(-1, 0, 0), 0.25f, EPSILON);
        assertHit(b3RayCastHull(b3MakeBoxHull(1, 1, 1).base, input),
                new b3Vec3(-1, 0, 0), new b3Vec3(-1, 0, 0), 3.0f / 8.0f, EPSILON);
    }

    @Test
    void sphereRayCastCoversHitMissClipAndInitialOverlap() {
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 1.0f);
        assertHit(b3RayCastSphere(sphere, ray(-4, 0, 0, 8, 0, 0, 1)),
                new b3Vec3(-1, 0, 0), new b3Vec3(-1, 0, 0), 3.0f / 8.0f, 1e-5f);
        assertHit(b3RayCastSphere(sphere, ray(0, 4, 0, 0, -8, 0, 1)),
                new b3Vec3(0, 1, 0), new b3Vec3(0, 1, 0), 3.0f / 8.0f, 1e-5f);
        assertFalse(b3RayCastSphere(sphere, ray(-4, 3, 0, 8, 0, 0, 1)).hit);
        assertFalse(b3RayCastSphere(sphere, ray(-4, 0, 0, 8, 0, 0, 0.374f)).hit);
        assertTrue(b3RayCastSphere(sphere, ray(-4, 0.999f, 0, 8, 0, 0, 1)).hit);
        assertFalse(b3RayCastSphere(sphere, ray(-4, 1.001f, 0, 8, 0, 0, 1)).hit);

        b3RayCastInput inside = ray(0.3f, 0, 0, 8, 0, 0, 1);
        b3CastOutput overlap = b3RayCastSphere(sphere, inside);
        assertTrue(overlap.hit);
        assertEquals(0.0f, overlap.fraction);
        assertVec(inside.origin, overlap.point, 0.0f);
        assertVec(b3Vec3_zero, overlap.normal, 0.0f);
        assertTrue(b3RayCastSphere(sphere, ray(0.5f, 0, 0, 0, 0, 0, 1)).hit);
        assertFalse(b3RayCastSphere(sphere, ray(3, 0, 0, 0, 0, 0, 1)).hit);
    }

    /**
     * Direct remainder of the upstream sphere ray-cast subtests.
     */
    @Test
    void sphereRayCastCoversAllUpstreamDirectionsAndOffsets() {
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 1.0f);
        assertHit(b3RayCastSphere(sphere, ray(0, 0, -4, 0, 0, 8, 1)),
                new b3Vec3(0, 0, -1), new b3Vec3(0, 0, -1), 3.0f / 8.0f, 1e-5f);
        assertHit(b3RayCastSphere(new b3Sphere(new b3Vec3(5, 0, 0), 2),
                ray(0, 0, 0, 10, 0, 0, 1)),
                new b3Vec3(3, 0, 0), new b3Vec3(-1, 0, 0), 0.3f, 1e-5f);
        float k = 0.70710678f;
        assertHit(b3RayCastSphere(sphere, ray(-3, -3, 0, 6, 6, 0, 1)),
                new b3Vec3(-k, -k, 0), new b3Vec3(-k, -k, 0), 0.382149f, 1e-4f);
        assertFalse(b3RayCastSphere(sphere, ray(-4, 0, 0, -8, 0, 0, 1)).hit);
        assertFalse(b3RayCastSphere(sphere, ray(-4, 0, 0, 8, 0, 0, 0.3f)).hit);
        assertEquals(3.0f / 8.0f,
                b3RayCastSphere(sphere, ray(-4, 0, 0, 8, 0, 0, 0.376f)).fraction, 1e-5f);
    }

    @Test
    void capsuleRayCastCoversSideCapsOverlapAndDegenerateCases() {
        b3Capsule capsule = new b3Capsule(new b3Vec3(-2, 0, 0), new b3Vec3(2, 0, 0), 1.0f);
        assertHit(b3RayCastCapsule(capsule, ray(0, 3, 0, 0, -6, 0, 1)),
                new b3Vec3(0, 1, 0), new b3Vec3(0, 1, 0), 1.0f / 3.0f, 1e-5f);
        assertHit(b3RayCastCapsule(capsule, ray(-3, 3, 0, 4, -4, 0, 1)),
                new b3Vec3(-1, 1, 0), new b3Vec3(0, 1, 0), 0.5f, 1e-4f);
        assertHit(b3RayCastCapsule(capsule, ray(5, 0, 0, -8, 0, 0, 1)),
                new b3Vec3(3, 0, 0), new b3Vec3(1, 0, 0), 0.25f, 1e-5f);
        assertFalse(b3RayCastCapsule(capsule, ray(0, 3, 0, 8, 0, 0, 1)).hit);
        assertFalse(b3RayCastCapsule(capsule, ray(0, 5, 0, 0, -1, 0, 1)).hit);

        b3CastOutput overlap = b3RayCastCapsule(capsule, ray(0, 0, 0, 0, -5, 0, 1));
        assertTrue(overlap.hit);
        assertEquals(0.0f, overlap.fraction);
        assertVec(b3Vec3_zero, overlap.point, 0.0f);
        assertVec(b3Vec3_zero, overlap.normal, 0.0f);
        assertTrue(b3RayCastCapsule(capsule, ray(2.5f, 0, 0, 0, 0, 5, 1)).hit);
        assertFalse(b3RayCastCapsule(capsule, ray(0, 3, 0, 0, 0, 0, 1)).hit);

        b3Capsule degenerate = new b3Capsule(b3Vec3_zero, b3Vec3_zero, 1.0f);
        assertHit(b3RayCastCapsule(degenerate, ray(-4, 0, 0, 8, 0, 0, 1)),
                new b3Vec3(-1, 0, 0), new b3Vec3(-1, 0, 0), 3.0f / 8.0f, 1e-5f);
    }

    /**
     * Direct remainder of the upstream capsule ray-cast subtests.
     */
    @Test
    void capsuleRayCastCoversTransverseCapsClippingAndParallelCases() {
        b3Capsule capsule = new b3Capsule(new b3Vec3(-2, 0, 0), new b3Vec3(2, 0, 0), 1);
        assertHit(b3RayCastCapsule(capsule, ray(0, 0, 3, 0, 0, -6, 1)),
                new b3Vec3(0, 0, 1), new b3Vec3(0, 0, 1), 1.0f / 3.0f, 1e-5f);
        assertHit(b3RayCastCapsule(capsule, ray(-1, 3, 0, 0, -6, 0, 1)),
                new b3Vec3(-1, 1, 0), new b3Vec3(0, 1, 0), 1.0f / 3.0f, 1e-5f);

        float k = 0.70710678f;
        assertHit(b3RayCastCapsule(capsule, ray(4, 2, 0, -4, -4, 0, 1)),
                new b3Vec3(2 + k, k, 0), new b3Vec3(k, k, 0), 0.323223f, 1e-4f);
        assertHit(b3RayCastCapsule(capsule, ray(-4, 2, 0, 4, -4, 0, 1)),
                new b3Vec3(-2 - k, k, 0), new b3Vec3(-k, k, 0), 0.323223f, 1e-4f);

        assertFalse(b3RayCastCapsule(capsule, ray(0, 3, 0, 0, 4, 0, 1)).hit);
        assertFalse(b3RayCastCapsule(capsule, ray(0, 4, 2, 0, -8, 0, 1)).hit);
        assertFalse(b3RayCastCapsule(capsule, ray(4, 3, 0, 0, -6, 0, 1)).hit);
        assertFalse(b3RayCastCapsule(capsule, ray(0, 3, 0, 0, -6, 0, 0.3f)).hit);
        assertEquals(1.0f / 3.0f,
                b3RayCastCapsule(capsule, ray(0, 3, 0, 0, -6, 0, 0.5f)).fraction, 1e-5f);
        assertTrue(b3RayCastCapsule(capsule, ray(0, 0, 0, 0, 0, 0, 1)).hit);

        b3Capsule axisY = new b3Capsule(new b3Vec3(0, 0, 0), new b3Vec3(0, 10, 0), 1);
        b3RayCastInput nearParallelY = ray(1.0001f, 100, 0, -0.001f, -200, 0, 1);
        b3CastOutput yHit = b3RayCastCapsule(axisY, nearParallelY);
        assertCapsuleSurfaceAndRay(axisY, nearParallelY, yHit);

        b3RayCastInput nearParallelX = ray(-1000, 1.0001f, 0, 2000, -0.001f, 0, 1);
        b3CastOutput xHit = b3RayCastCapsule(capsule, nearParallelX);
        assertCapsuleSurfaceAndRay(capsule, nearParallelX, xHit);
    }

    /**
     * Direct hull branch of upstream RayCastOverlapConventionTest.
     */
    @Test
    void hullRayCastUsesTheSharedInitialOverlapConvention() {
        b3HullData hull = b3MakeBoxHull(1, 1, 1).base;
        b3Vec3 inside = new b3Vec3(0.3f, 0.2f, 0.1f);
        assertInitialOverlap(b3RayCastHull(hull,
                new b3RayCastInput(inside, new b3Vec3(8, 0, 0), 1)), inside);
        assertInitialOverlap(b3RayCastHull(hull,
                new b3RayCastInput(inside, b3Vec3_zero, 1)), inside);
        assertFalse(b3RayCastHull(hull,
                new b3RayCastInput(new b3Vec3(3, 0, 0), b3Vec3_zero, 1)).hit);
    }

    @Test
    void farOriginSkewRaysStayAtTheSinglePrecisionErrorFloor() {
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 1.0f);
        b3Capsule capsule = new b3Capsule(new b3Vec3(-2, 0, 0),
                new b3Vec3(2, 0, 0), 1.0f);
        b3Vec3 hit = new b3Vec3(0, 0, 1);
        float[] offsets = { -0.7f, 0.0f, 0.7f };
        float[] distances = { 1e1f, 1e2f, 1e3f, 1e4f, 1e5f, 1e6f, 1e7f };
        double[] worstSphere = new double[distances.length];
        double[] worstCapsule = new double[distances.length];

        for (int i = 0; i < distances.length; ++i) {
            float distance = distances[i];
            for (float x : offsets) {
                for (float y : offsets) {
                    b3Vec3 direction = b3Normalize(new b3Vec3(x, y, 1.0f));
                    b3Vec3 origin = b3MulAdd(hit, distance, direction);
                    b3Vec3 translation = b3MulSV(-2.0f * distance, direction);
                    b3RayCastInput input = new b3RayCastInput(origin, translation, 1.0f);
                    b3CastOutput sphereOutput = b3RayCastSphere(sphere, input);
                    b3CastOutput capsuleOutput = b3RayCastCapsule(capsule, input);
                    double sphereError = sphereOutput.hit
                            ? sphereHitError(sphere, input, sphereOutput.point)
                            : 1.0e30;
                    double capsuleError = capsuleOutput.hit
                            ? capsuleHitError(capsule, input, capsuleOutput.point)
                            : 1.0e30;
                    worstSphere[i] = Math.max(worstSphere[i], sphereError);
                    worstCapsule[i] = Math.max(worstCapsule[i], capsuleError);
                }
            }
        }

        for (int i = 0; i < distances.length; ++i) {
            if (distances[i] < 1.0e7f) {
                double floor = 16.0 * distances[i] * EPSILON + 2.0e-6;
                assertTrue(worstSphere[i] < floor,
                        "sphere error at " + distances[i] + ": " + worstSphere[i]);
                assertTrue(worstCapsule[i] < floor,
                        "capsule error at " + distances[i] + ": " + worstCapsule[i]);
            }
        }
        assertTrue(worstSphere[5] < 0.5);
        assertTrue(worstCapsule[5] < 0.5);
    }

    private static double sphereHitError(b3Sphere shape, b3RayCastInput input,
            b3Vec3 point) {
        double sx = (double) input.origin.x - shape.center.x;
        double sy = (double) input.origin.y - shape.center.y;
        double sz = (double) input.origin.z - shape.center.z;
        double tx = input.translation.x;
        double ty = input.translation.y;
        double tz = input.translation.z;
        double length = Math.sqrt(tx * tx + ty * ty + tz * tz);
        double dx = tx / length;
        double dy = ty / length;
        double dz = tz / length;
        double b = sx * dx + sy * dy + sz * dz;
        double c = sx * sx + sy * sy + sz * sz - (double) shape.radius * shape.radius;
        double distance = -b - Math.sqrt(b * b - c);
        double ex = point.x - (input.origin.x + distance * dx);
        double ey = point.y - (input.origin.y + distance * dy);
        double ez = point.z - (input.origin.z + distance * dz);
        return Math.sqrt(ex * ex + ey * ey + ez * ez);
    }

    private static double capsuleHitError(b3Capsule shape, b3RayCastInput input,
            b3Vec3 point) {
        double ax = (double) shape.center2.x - shape.center1.x;
        double ay = (double) shape.center2.y - shape.center1.y;
        double az = (double) shape.center2.z - shape.center1.z;
        double axisLength = Math.sqrt(ax * ax + ay * ay + az * az);
        ax /= axisLength;
        ay /= axisLength;
        az /= axisLength;

        double sx = (double) input.origin.x - shape.center1.x;
        double sy = (double) input.origin.y - shape.center1.y;
        double sz = (double) input.origin.z - shape.center1.z;
        double tx = input.translation.x;
        double ty = input.translation.y;
        double tz = input.translation.z;
        double translationLength = Math.sqrt(tx * tx + ty * ty + tz * tz);
        double dx = tx / translationLength;
        double dy = ty / translationLength;
        double dz = tz / translationLength;
        double sa = sx * ax + sy * ay + sz * az;
        double da = dx * ax + dy * ay + dz * az;
        double spx = sx - sa * ax;
        double spy = sy - sa * ay;
        double spz = sz - sa * az;
        double dpx = dx - da * ax;
        double dpy = dy - da * ay;
        double dpz = dz - da * az;
        double a = dpx * dpx + dpy * dpy + dpz * dpz;
        double b = 2.0 * (spx * dpx + spy * dpy + spz * dpz);
        double c = spx * spx + spy * spy + spz * spz
                - (double) shape.radius * shape.radius;
        double distance = (-b - Math.sqrt(b * b - 4.0 * a * c)) / (2.0 * a);
        double ex = point.x - (input.origin.x + distance * dx);
        double ey = point.y - (input.origin.y + distance * dy);
        double ez = point.z - (input.origin.z + distance * dz);
        return Math.sqrt(ex * ex + ey * ey + ez * ez);
    }

    private static b3RayCastInput ray(float ox, float oy, float oz, float dx, float dy, float dz,
            float maxFraction) {
        return new b3RayCastInput(new b3Vec3(ox, oy, oz), new b3Vec3(dx, dy, dz), maxFraction);
    }

    private static void assertEquivalentHullMass(b3BoxHull expected, b3BoxHull actual,
            b3Vec3 expectedCenter) {
        b3MassData expectedMass = b3ComputeHullMass(expected.base, 1.0f);
        b3MassData actualMass = b3ComputeHullMass(actual.base, 1.0f);
        assertEquals(expectedMass.mass, actualMass.mass, EPSILON);
        assertVec(expectedCenter, actualMass.center, EPSILON);
        assertMatrixZero(b3SubMM(expected.base.centralInertia, actual.base.centralInertia));
    }

    private static void assertMatrixZero(b3Matrix3 matrix) {
        assertVec(b3Vec3_zero, matrix.cx, EPSILON);
        assertVec(b3Vec3_zero, matrix.cy, EPSILON);
        assertVec(b3Vec3_zero, matrix.cz, EPSILON);
    }

    private static void assertCapsuleSurfaceAndRay(b3Capsule capsule, b3RayCastInput input,
            b3CastOutput output) {
        assertTrue(output.hit);
        b3Vec3 onSegment = b3PointToSegmentDistance(capsule.center1, capsule.center2, output.point);
        assertEquals(capsule.radius, b3Distance(output.point, onSegment), 1e-3f);
        assertVec(output.point, b3MulAdd(input.origin, output.fraction, input.translation), 1e-3f);
    }

    private static void assertInitialOverlap(b3CastOutput output, b3Vec3 origin) {
        assertTrue(output.hit);
        assertEquals(0.0f, output.fraction);
        assertVec(origin, output.point, EPSILON);
        assertVec(b3Vec3_zero, output.normal, 0.0f);
    }

    private static void assertHit(b3CastOutput output, b3Vec3 point, b3Vec3 normal, float fraction,
            float tolerance) {
        assertTrue(output.hit);
        assertVec(point, output.point, tolerance);
        assertVec(normal, output.normal, tolerance);
        assertEquals(fraction, output.fraction, tolerance);
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance, "x");
        assertEquals(expected.y, actual.y, tolerance, "y");
        assertEquals(expected.z, actual.z, tolerance, "z");
    }
}
