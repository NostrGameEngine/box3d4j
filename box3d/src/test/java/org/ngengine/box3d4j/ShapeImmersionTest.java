// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Distance;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetHullPoints;
import static org.ngengine.box3d4j.B3.b3IsValidVec3;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyWind;
import static org.ngengine.box3d4j.B3.b3Shape_GetSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3Shape_SetCapsule;
import static org.ngengine.box3d4j.B3.b3Shape_SetHull;
import static org.ngengine.box3d4j.B3.b3Shape_SetSphere;
import static org.ngengine.box3d4j.B3.b3Shape_SetSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Cached geometry, wind wake-up and clipping against the water plane from test_shape.c.
 */
final class ShapeImmersionTest {
    private static void checkShapeCentroid(b3ShapeId id, b3Vec3 expected) {
        b3Vec3 actual = B3WorldPort.localShapeCenter(id);
        assertTrue(b3Distance(actual, expected) < 1.0e-5f);
    }

    @Test
    void shapeApplyWindWakeTest() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = b3Vec3_zero;
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.isAwake = false;
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3BoxHull boxHull = b3MakeBoxHull(0.25f, 0.25f, 0.25f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3ShapeId shapeId = b3CreateHullShape(bodyId, shapeDef, boxHull.base);

        // Wind needs a prior step
        b3World_Step(worldId, 1.0f / 60.0f, 4);
        assertTrue(b3Body_IsAwake(bodyId) == false);

        b3Shape_ApplyWind(shapeId, new b3Vec3(20.0f, 0.0f, 0.0f), 1.0f, 0.0f, false);
        assertTrue(b3Body_IsAwake(bodyId) == false);

        b3Shape_ApplyWind(shapeId, new b3Vec3(20.0f, 0.0f, 0.0f), 1.0f, 0.0f, true);
        assertTrue(b3Body_IsAwake(bodyId));

        b3World_Step(worldId, 1.0f / 60.0f, 4);

        b3Vec3 v = b3Body_GetLinearVelocity(bodyId);
        assertTrue(v.x > 0.0f);

        b3DestroyWorld(worldId);
    }

    @Test
    void shapeBuoyancyContinuityTest() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        // Buoyancy needs a prior step
        b3World_Step(worldId, 1.0f / 60.0f, 1);

        b3Capsule tiltedCapsule =
                new b3Capsule(new b3Vec3(-0.5f, 0.1f, 0.2f), new b3Vec3(0.4f, -0.2f, -0.1f), 0.3f);
        b3Quat boxRotation = b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1.0f, 2.0f, 3.0f)), 0.4f);
        b3Transform boxTransform = new b3Transform(new b3Vec3(0.1f, 0.2f, -0.1f), boxRotation);
        b3BoxHull offsetBox = b3MakeTransformedBoxHull(0.6f, 0.2f, 0.3f, boxTransform);
        b3Quat rotation = b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(0.3f, -1.0f, 0.5f)), 0.7f);
        b3Vec3 angularVelocity = new b3Vec3(2.0f, -1.0f, 0.5f);

        for (int type = 0; type < 2; ++type) {
            float[] velocities = new float[2];
            b3Vec3[] angularDeltas = new b3Vec3[2];
            for (int pass = 0; pass < 2; ++pass) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.gravityScale = 0.0f;
                bodyDef.position = new b3Pos(3.0f * type, 0.0f, 0.0f);
                bodyDef.rotation = rotation;
                bodyDef.angularVelocity = angularVelocity;
                b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

                b3ShapeDef shapeDef = b3DefaultShapeDef();
                shapeDef.density = 1.0f;
                b3ShapeId shapeId;
                b3Transform xf = new b3Transform(new b3Vec3(3.0f * type, 0.0f, 0.0f), rotation);
                float top = -Float.MAX_VALUE;
                if (type == 0) {
                    shapeId = b3CreateCapsuleShape(bodyId, shapeDef, tiltedCapsule);
                    top = b3MaxFloat(b3TransformPoint(xf, tiltedCapsule.center1).y,
                                  b3TransformPoint(xf, tiltedCapsule.center2).y)
                            + tiltedCapsule.radius;
                } else {
                    shapeId = b3CreateHullShape(bodyId, shapeDef, offsetBox.base);
                    b3Vec3[] points = b3GetHullPoints(offsetBox.base);
                    for (int i = 0; i < offsetBox.base.vertexCount; ++i) {
                        top = b3MaxFloat(top, b3TransformPoint(xf, points[i]).y);
                    }
                }

                float offset = pass == 0 ? top + 0.01f : top - 0.0001f;
                b3Pos waterPosition = new b3Pos(0.0f, offset, 0.0f);
                b3Shape_ApplyBuoyancy(shapeId, new b3Vec3(0.0f, 1.0f, 0.0f), waterPosition, 2.0f, b3Vec3_zero,
                        0.0f, 1.0f, true);

                b3World_Step(worldId, 1.0f / 60.0f, 1);
                velocities[pass] = b3Body_GetLinearVelocity(bodyId).y;
                angularDeltas[pass] = b3Sub(b3Body_GetAngularVelocity(bodyId), angularVelocity);
                b3DestroyBody(bodyId);
            }

            assertTrue(velocities[0] > 0.0f);
            assertTrue(Math.abs(velocities[1] / velocities[0] - 1.0f) < 0.0001f);

            float angularScale = b3Length(angularDeltas[0]);
            assertTrue(angularScale > 0.0f);
            assertTrue(
                    Math.abs(b3Length(b3Sub(angularDeltas[1], angularDeltas[0])) / angularScale) < 0.0001f);
        }

        b3DestroyWorld(worldId);
    }

    @Test
    void shapeMaterialRecycleTest() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, bodyDef);
        b3BoxHull groundHull = b3MakeBoxHull(10.0f, 0.5f, 10.0f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3ShapeId groundShapeId = b3CreateHullShape(groundId, shapeDef, groundHull.base);

        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 1.0f, 0.0f);
        bodyDef.enableSleep = false;
        b3BodyId crateId = b3CreateBody(worldId, bodyDef);
        b3BoxHull crateHull = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3CreateHullShape(crateId, shapeDef, crateHull.base);

        float timeStep = 1.0f / 60.0f;
        for (int i = 0; i < 60; ++i) {
            b3World_Step(worldId, timeStep, 4);
        }

        assertTrue(b3World_GetCounters(worldId).recycledContactCount > 0);

        b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial(groundShapeId);
        material.tangentVelocity = new b3Vec3(1.0f, 0.0f, 0.0f);
        b3Shape_SetSurfaceMaterial(groundShapeId, material);

        for (int i = 0; i < 60; ++i) {
            b3World_Step(worldId, timeStep, 4);
        }

        b3Vec3 v = b3Body_GetLinearVelocity(crateId);
        assertTrue(v.x > 0.9f);

        b3DestroyWorld(worldId);
    }

    @Test
    void shapeSetGeometryCentroidTest() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3BoxHull boxHull = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3ShapeId shapeId = b3CreateHullShape(bodyId, shapeDef, boxHull.base);
        checkShapeCentroid(shapeId, b3Vec3_zero);

        b3Vec3 offset = new b3Vec3(2.0f, -1.0f, 3.0f);
        b3BoxHull offsetHull = b3MakeOffsetBoxHull(0.5f, 0.5f, 0.5f, offset);
        b3Shape_SetHull(shapeId, offsetHull.base);
        checkShapeCentroid(shapeId, offset);

        b3Sphere movedSphere = new b3Sphere(new b3Vec3(-3.0f, 1.0f, 0.5f), 0.5f);
        b3Shape_SetSphere(shapeId, movedSphere);
        checkShapeCentroid(shapeId, movedSphere.center);

        b3Capsule movedCapsule =
                new b3Capsule(new b3Vec3(1.0f, 2.0f, 0.0f), new b3Vec3(3.0f, 2.0f, 0.0f), 0.25f);
        b3Shape_SetCapsule(shapeId, movedCapsule);
        checkShapeCentroid(shapeId, new b3Vec3(2.0f, 2.0f, 0.0f));

        b3World_Step(worldId, 1.0f / 60.0f, 4);

        b3DestroyWorld(worldId);
    }

    @Test
    void submergedCapsuleTest() {
        float halfLength = 0.5f;
        float radius = 0.25f;
        b3Capsule shape = new b3Capsule(
                new b3Vec3(0.0f, -halfLength, 0.0f), new b3Vec3(0.0f, halfLength, 0.0f), radius);
        float fullVolume = B3_PI * radius * radius * (2.0f * halfLength + (4.0f / 3.0f) * radius);

        // tilt, offset, volume, lateral centroid, axial centroid
        float[][] cases = {
                {0.000000000f, 0.300000000f, 1.898045562e-01f, 0.000000000e+00f, -1.851293103e-01f},
                {0.000000000f, -0.600000000f, 1.413716694e-02f, 0.000000000e+00f, -6.531250000e-01f},
                {1.570796327f, 0.100000000f, 1.981201318e-01f, -5.140447395e-02f, 0.0f},
                {1.570796327f, -0.200000000f, 1.205141501e-02f, -2.196926931e-01f, 0.0f},
                {0.300000000f, 0.200000000f, 1.720055332e-01f, -5.517448830e-03f, -2.297866233e-01f},
                {1.000000000f, -0.100000000f, 9.458951532e-02f, -5.043551771e-02f, -3.901813099e-01f},
                {2.200000000f, 0.350000000f, 2.381893628e-01f, -1.087323115e-02f, 5.545628075e-02f},
                {0.001000000f, 0.500000000f, 2.290745134e-01f, -1.339285538e-05f, -8.482129656e-02f},
                {1.569796327f, 0.000000000f, 1.308996939e-01f, -1.030145336e-01f, -8.759009424e-04f},
                {0.700000000f, 0.000000000f, 1.308996939e-01f, -1.974113392e-02f, -3.276236361e-01f},
        };

        int caseCount = cases.length;
        for (int i = 0; i < caseCount; ++i) {
            float tilt = cases[i][0];
            b3Plane plane = new b3Plane(
                    new b3Vec3((float) Math.sin(tilt), (float) Math.cos(tilt), 0.0f), cases[i][1]);
            B3Buoyancy.Volume result = B3Buoyancy.capsule(shape, plane.normal, plane.offset);

            assertTrue(Math.abs(result.volume() - cases[i][2]) < 0.0005f * fullVolume);
            assertTrue(Math.abs(result.center().x - cases[i][3]) < 0.01f * radius);
            assertTrue(Math.abs(result.center().y - cases[i][4]) < 0.01f * radius);
            assertTrue(Math.abs(result.center().z) < 0.01f * radius);
        }

        // Dry and fully wet
        b3Plane low = new b3Plane(new b3Vec3(0.0f, 1.0f, 0.0f), -1.0f);
        assertTrue(B3Buoyancy.capsule(shape, low.normal, low.offset).volume() == 0.0f);

        b3Plane high = new b3Plane(new b3Vec3(0.0f, 1.0f, 0.0f), 1.0f);
        B3Buoyancy.Volume full = B3Buoyancy.capsule(shape, high.normal, high.offset);
        assertTrue(Math.abs(full.volume() - fullVolume) < Math.ulp(1.0f) * fullVolume);
        assertTrue(Math.abs(full.center().x) < 1.0e-6f);
        assertTrue(Math.abs(full.center().y) < 1.0e-6f);
        assertTrue(Math.abs(full.center().z) < 1.0e-6f);

        // Shallow submersion across angles with a non-power-of-two radius
        {
            float testRadius = 0.3f;
            b3Capsule capsule = new b3Capsule(
                    new b3Vec3(0.0f, -halfLength, 0.0f), new b3Vec3(0.0f, halfLength, 0.0f), testRadius);
            float[] tilts = {0.0f, 1.0e-4f, 0.5f, 1.0f, 0.5f * B3_PI - 1.0e-4f, 0.5f * B3_PI};
            float[] depths = {1.0e-7f, 1.0e-6f, 1.0e-5f, 1.0e-4f, 5.0e-4f, 1.0e-3f};

            int tiltCount = tilts.length;
            int depthCount = depths.length;
            for (int i = 0; i < tiltCount; ++i) {
                float tilt = tilts[i];
                float s = (float) Math.sin(tilt);
                float c = (float) Math.cos(tilt);
                float reach = b3AbsFloat(c) * halfLength + testRadius;

                for (int j = 0; j < depthCount; ++j) {
                    float depth = depths[j] * testRadius;
                    b3Plane plane = new b3Plane(new b3Vec3(s, c, 0.0f), -reach + depth);
                    B3Buoyancy.Volume result = B3Buoyancy.capsule(capsule, plane.normal, plane.offset);

                    assertTrue(result.volume() >= 0.0f);
                    if (result.volume() > 0.0f) {
                        float clampedY = b3ClampFloat(result.center().y, -halfLength, halfLength);
                        float dx = result.center().x;
                        float dy = result.center().y - clampedY;
                        float dz = result.center().z;
                        float dist = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
                        assertTrue(dist <= 1.001f * testRadius);

                        float phi = b3Dot(plane.normal, result.center()) - plane.offset;
                        assertTrue(phi <= 1.0e-4f * testRadius);
                    }
                }
            }

            // Vertical cap tip against exact spherical cap closed form
            float[] capDepths = {1.0e-4f, 5.0e-4f, 1.0e-3f, 1.0e-2f};
            int capDepthCount = capDepths.length;
            for (int i = 0; i < capDepthCount; ++i) {
                float d = capDepths[i] * testRadius;
                b3Plane plane = new b3Plane(new b3Vec3(0.0f, 1.0f, 0.0f), -halfLength - testRadius + d);
                B3Buoyancy.Volume result = B3Buoyancy.capsule(capsule, plane.normal, plane.offset);

                float a = 2.0f * testRadius - d;
                float b = 3.0f * testRadius - d;
                float expectedVolume = (B3_PI / 3.0f) * d * d * b;
                float expectedY = -halfLength - 0.75f * a * a / b;

                assertTrue(Math.abs(result.volume() - expectedVolume) < 0.01f * expectedVolume);
                assertTrue(Math.abs(result.center().x) < 1.0e-6f);
                assertTrue(Math.abs(result.center().y - expectedY) < 1.0e-4f * testRadius);
                assertTrue(Math.abs(result.center().z) < 1.0e-6f);
            }
        }

        // Degenerate capsule matches sphere; non-positive radius returns zero
        {
            b3Capsule degenerate =
                    new b3Capsule(new b3Vec3(1.0f, 2.0f, 3.0f), new b3Vec3(1.0f, 2.0f, 3.0f), 0.4f);
            b3Sphere sphere = new b3Sphere(new b3Vec3(1.0f, 2.0f, 3.0f), 0.4f);
            b3Vec3 normal = b3Normalize(new b3Vec3(0.3f, 0.9f, -0.2f));
            b3Plane plane = new b3Plane(normal, b3Dot(normal, sphere.center) - 0.1f);

            B3Buoyancy.Volume capResult = B3Buoyancy.capsule(degenerate, plane.normal, plane.offset);
            B3Buoyancy.Volume sphereResult = B3Buoyancy.sphere(sphere, plane.normal, plane.offset);
            assertTrue(Math.abs(capResult.volume() - sphereResult.volume()) < 1.0e-6f);
            assertTrue(Math.abs(b3Length(b3Sub(capResult.center(), sphereResult.center()))) < 1.0e-6f);

            b3Capsule zeroRadius = new b3Capsule(
                    new b3Vec3(0.0f, -halfLength, 0.0f), new b3Vec3(0.0f, halfLength, 0.0f), 0.0f);
            b3Capsule negativeRadius = new b3Capsule(
                    new b3Vec3(0.0f, -halfLength, 0.0f), new b3Vec3(0.0f, halfLength, 0.0f), -0.25f);
            assertTrue(B3Buoyancy.capsule(zeroRadius, high.normal, high.offset).volume() == 0.0f);
            assertTrue(B3Buoyancy.capsule(negativeRadius, high.normal, high.offset).volume() == 0.0f);

            b3Capsule tinyCapsule = new b3Capsule(
                    new b3Vec3(0.0f, -1.0e-12f, 0.0f), new b3Vec3(0.0f, 1.0e-12f, 0.0f), 1.0e-15f);
            b3Plane tinyCut = new b3Plane(new b3Vec3(1.0f, 0.0f, 0.0f), 0.0f);
            B3Buoyancy.Volume tinyResult = B3Buoyancy.capsule(tinyCapsule, tinyCut.normal, tinyCut.offset);
            assertTrue(tinyResult.volume() == 0.0f);
            assertTrue(b3IsValidVec3(tinyResult.center()));
        }

        // Rigid transform invariance on an offset, arbitrarily rotated capsule
        {
            b3Quat rotation = b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1.0f, -2.0f, 3.0f)), 1.1f);
            b3Transform xf = new b3Transform(new b3Vec3(3.5f, -2.2f, 1.7f), rotation);
            b3Capsule moved = new b3Capsule(
                    b3TransformPoint(xf, shape.center1), b3TransformPoint(xf, shape.center2), shape.radius);

            b3Plane localPlane =
                    new b3Plane(new b3Vec3((float) Math.sin(1.0f), (float) Math.cos(1.0f), 0.0f), -0.1f);
            b3Vec3 movedNormal = b3RotateVector(xf.q, localPlane.normal);
            b3Plane movedPlane = new b3Plane(movedNormal, localPlane.offset + b3Dot(movedNormal, xf.p));

            B3Buoyancy.Volume expected = B3Buoyancy.capsule(shape, localPlane.normal, localPlane.offset);
            B3Buoyancy.Volume actual = B3Buoyancy.capsule(moved, movedPlane.normal, movedPlane.offset);
            b3Vec3 expectedCenter = b3TransformPoint(xf, expected.center());

            assertTrue(Math.abs(actual.volume() - expected.volume()) < 1.0e-5f * fullVolume);
            assertTrue(Math.abs(b3Length(b3Sub(actual.center(), expectedCenter))) < 1.0e-4f * radius);

            b3Plane movedHigh = new b3Plane(movedNormal, 10.0f + b3Dot(movedNormal, xf.p));
            B3Buoyancy.Volume movedFull = B3Buoyancy.capsule(moved, movedHigh.normal, movedHigh.offset);
            assertTrue(Math.abs(movedFull.volume() - fullVolume) < 1.0e-5f * fullVolume);
            assertTrue(Math.abs(b3Length(b3Sub(movedFull.center(), xf.p))) < 1.0e-5f);
        }
    }

    @Test
    void submergedHullTest() {
        b3BoxHull cube = b3MakeBoxHull(1.0f, 1.0f, 1.0f);

        // Axis aligned cut
        {
            b3Plane plane = new b3Plane(new b3Vec3(0.0f, 1.0f, 0.0f), 0.3f);
            B3Buoyancy.Volume result = B3Buoyancy.hull(cube.base, plane.normal, plane.offset);
            assertTrue(Math.abs(result.volume() - 5.2f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().x) < 1.0e-5f);
            assertTrue(Math.abs(result.center().y + 0.35f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().z) < 1.0e-5f);
        }

        // Through two opposite edges, a triangular prism
        {
            float k = (float) Math.sqrt(0.5f);
            b3Plane plane = new b3Plane(new b3Vec3(k, k, 0.0f), 0.0f);
            B3Buoyancy.Volume result = B3Buoyancy.hull(cube.base, plane.normal, plane.offset);
            assertTrue(Math.abs(result.volume() - 4.0f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().x + 1.0f / 3.0f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().y + 1.0f / 3.0f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().z) < 1.0e-5f);
        }

        // Corner tetrahedron
        {
            float k = (float) Math.sqrt(1.0f / 3.0f);
            b3Plane plane = new b3Plane(new b3Vec3(k, k, k), -2.0f * k);
            B3Buoyancy.Volume result = B3Buoyancy.hull(cube.base, plane.normal, plane.offset);
            assertTrue(Math.abs(result.volume() - 1.0f / 6.0f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().x + 0.75f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().y + 0.75f) < 1.0e-5f);
            assertTrue(Math.abs(result.center().z + 0.75f) < 1.0e-5f);
        }

        // Sphere cap against the closed form for a half
        {
            b3Sphere ball = new b3Sphere(new b3Vec3(1.0f, 2.0f, 3.0f), 0.5f);
            b3Plane plane = new b3Plane(new b3Vec3(0.0f, 1.0f, 0.0f), 2.0f);
            B3Buoyancy.Volume result = B3Buoyancy.sphere(ball, plane.normal, plane.offset);
            assertTrue(Math.abs(result.volume() - (2.0f / 3.0f) * B3_PI * 0.125f) < 1.0e-6f);
            assertTrue(Math.abs(result.center().y - (2.0f - 0.375f * 0.5f)) < 1.0e-6f);
        }
    }
}
