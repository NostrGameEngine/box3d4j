package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HUGE;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetInverseMass;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Direct Java ports of the current additions to upstream {@code test_body.c}.
 */
final class BodyCurrentUpstreamTest {
    private static final float TOLERANCE = 1.0e-6f;

    private static b3Matrix3 diagonalInertia() {
        return new b3Matrix3(new b3Vec3(2, 0, 0), new b3Vec3(0, 4, 0), new b3Vec3(0, 0, 8));
    }

    @Test
    void deferredMassExtents() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = 1.0f;
            shapeDef.updateBodyMass = false;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.5f);

            b3BodyId applyBody = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(applyBody, shapeDef, sphere);
            assertTrue(B3WorldPort.isBodyDirtyMassForTest(applyBody));
            assertEquals(B3_HUGE(), B3WorldPort.getBodyMinExtentForTest(applyBody));
            b3Body_ApplyMassFromShapes(applyBody);
            assertFalse(B3WorldPort.isBodyDirtyMassForTest(applyBody));
            assertTrue(B3WorldPort.getBodyMinExtentForTest(applyBody) < B3_HUGE());

            b3BodyId setBody = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(setBody, shapeDef, sphere);
            assertTrue(B3WorldPort.isBodyDirtyMassForTest(setBody));
            b3Body_SetMassData(setBody, massData(2.0f, new b3Vec3(),
                    new b3Matrix3(new b3Vec3(0.2f, 0, 0), new b3Vec3(0, 0.2f, 0),
                            new b3Vec3(0, 0, 0.2f))));
            assertFalse(B3WorldPort.isBodyDirtyMassForTest(setBody));
            assertTrue(B3WorldPort.getBodyMinExtentForTest(setBody) < B3_HUGE());
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void setMassDataRoundTrip() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(5, -3, 2);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Vec3 center = new b3Vec3(0.1f, 0.2f, 0.3f);
            b3Body_SetMassData(body, massData(3.0f, center, diagonalInertia()));
            assertEquals(3.0f, b3Body_GetMass(body), TOLERANCE);
            assertEquals(1.0f / 3.0f, b3Body_GetInverseMass(body), TOLERANCE);
            b3MassData mass = b3Body_GetMassData(body);
            assertEquals(3.0f, mass.mass, TOLERANCE);
            assertVec(center, mass.center, TOLERANCE);
            assertDiagonal(mass.inertia, 2, 4, 8, TOLERANCE);
            assertVec(center, b3Body_GetLocalCenter(body), TOLERANCE);
            assertDiagonal(b3Body_GetLocalRotationalInertia(body), 2, 4, 8, TOLERANCE);
            b3Matrix3 inverseWorld = b3Body_GetWorldInverseRotationalInertia(body);
            assertDiagonal(inverseWorld, 0.5f, 0.25f, 0.125f, 1e-5f);
            assertOffDiagonalZero(inverseWorld, 1e-5f);
            assertVec(new b3Vec3(5.1f, -2.8f, 2.3f), B3.b3ToVec3(b3Body_GetWorldCenter(body)), 1e-5f);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void setMassDataWorldInertiaRotated() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Body_SetMassData(body, massData(1, new b3Vec3(), diagonalInertia()));
            assertDiagonal(b3Body_GetLocalRotationalInertia(body), 2, 4, 8, TOLERANCE);
            b3Matrix3 inverseWorld = b3Body_GetWorldInverseRotationalInertia(body);
            assertDiagonal(inverseWorld, 0.25f, 0.5f, 0.125f, 1e-4f);
            assertOffDiagonalZero(inverseWorld, 1e-4f);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void setMassDataFixedRotation() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.fixedRotation = true;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Body_SetMassData(body, massData(5, new b3Vec3(), diagonalInertia()));
            assertEquals(5.0f, b3Body_GetMass(body), TOLERANCE);
            assertEquals(0.2f, b3Body_GetInverseMass(body), TOLERANCE);
            assertDiagonal(b3Body_GetLocalRotationalInertia(body), 2, 4, 8, TOLERANCE);
            assertDiagonal(b3Body_GetWorldInverseRotationalInertia(body), 0, 0, 0, TOLERANCE);
            assertDiagonal(b3Body_GetMassData(body).inertia, 2, 4, 8, TOLERANCE);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void setMassDataZeroMass() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Body_SetMassData(body, massData(0, new b3Vec3(), new b3Matrix3()));
            assertEquals(0.0f, b3Body_GetInverseMass(body), TOLERANCE);
            assertDiagonal(b3Body_GetLocalRotationalInertia(body), 0, 0, 0, TOLERANCE);
            assertDiagonal(b3Body_GetWorldInverseRotationalInertia(body), 0, 0, 0, TOLERANCE);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void setMassDataConsistentVelocity() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(7, 1, -4);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Vec3 omega = new b3Vec3(1, 2, 4);
            b3Body_SetLinearVelocity(body, new b3Vec3(1, -2, 3));
            b3Body_SetAngularVelocity(body, omega);
            b3Body_SetMassData(body, massData(3, new b3Vec3(0.5f, 0.25f, 0.125f),
                    diagonalInertia()));
            assertVec(new b3Vec3(0.25f, -0.125f, 2.25f), b3Body_GetLinearVelocity(body), TOLERANCE);
            assertVec(omega, b3Body_GetAngularVelocity(body), TOLERANCE);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void assertDiagonal(b3Matrix3 matrix, float x, float y, float z, float tolerance) {
        assertEquals(x, matrix.cx.x, tolerance);
        assertEquals(y, matrix.cy.y, tolerance);
        assertEquals(z, matrix.cz.z, tolerance);
    }

    private static b3MassData massData(float mass, b3Vec3 center, b3Matrix3 inertia) {
        b3MassData result = new b3MassData();
        result.mass = mass;
        result.center = center;
        result.inertia = inertia;
        return result;
    }

    private static void assertOffDiagonalZero(b3Matrix3 matrix, float tolerance) {
        assertEquals(0, matrix.cy.x, tolerance);
        assertEquals(0, matrix.cz.x, tolerance);
        assertEquals(0, matrix.cx.y, tolerance);
        assertEquals(0, matrix.cz.y, tolerance);
        assertEquals(0, matrix.cx.z, tolerance);
        assertEquals(0, matrix.cy.z, tolerance);
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance);
        assertEquals(expected.y, actual.y, tolerance);
        assertEquals(expected.z, actual.z, tolerance);
    }
}
