package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/**
 * Direct translation of the enabled cases in upstream test_body.c.
 */
final class BodyUpstreamTest {
    @Test
    void farSingleSphereMassUsesTheBodyCenterOfMassFrame() {
        float radius = 0.5f;
        float density = 1.0f;
        b3Vec3 center = new b3Vec3(100.0f, -50.0f, 75.0f);
        b3MassData massData = sphereBodyMass(new b3Vec3[] { center }, radius, density);

        float mass = density * (4.0f / 3.0f) * B3_PI * radius * radius * radius;
        float central = 0.4f * mass * radius * radius;
        assertEquals(mass, massData.mass, 1.0e-4f);
        assertVecEquals(center, massData.center, 1.0e-3f);
        assertEquals(central, massData.inertia.cx.x, 1.0e-3f);
        assertEquals(central, massData.inertia.cy.y, 1.0e-3f);
        assertEquals(central, massData.inertia.cz.z, 1.0e-3f);
        assertEquals(0.0f, massData.inertia.cy.x, 1.0e-3f);
        assertEquals(0.0f, massData.inertia.cz.x, 1.0e-3f);
        assertEquals(0.0f, massData.inertia.cz.y, 1.0e-3f);
    }

    @Test
    void farCubeOfSpheresKeepsItsSymmetricInertia() {
        float radius = 0.5f;
        float density = 1.0f;
        float halfExtent = 1.0f;
        b3Vec3 center = new b3Vec3(100.0f, 100.0f, 100.0f);
        b3Vec3[] centers = new b3Vec3[8];
        int index = 0;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                for (int sz = -1; sz <= 1; sz += 2) {
                    centers[index++] = new b3Vec3(
                            center.x + sx * halfExtent,
                            center.y + sy * halfExtent,
                            center.z + sz * halfExtent);
                }
            }
        }

        b3MassData massData = sphereBodyMass(centers, radius, density);
        float mass = density * (4.0f / 3.0f) * B3_PI * radius * radius * radius;
        float totalMass = 8.0f * mass;
        float diagonal = 8.0f * 0.4f * mass * radius * radius
                + 16.0f * mass * halfExtent * halfExtent;
        assertEquals(totalMass, massData.mass, 1.0e-3f);
        assertVecEquals(center, massData.center, 1.0e-2f);
        assertEquals(diagonal, massData.inertia.cx.x, 1.0e-2f);
        assertEquals(diagonal, massData.inertia.cy.y, 1.0e-2f);
        assertEquals(diagonal, massData.inertia.cz.z, 1.0e-2f);
        assertEquals(0.0f, massData.inertia.cy.x, 1.0e-2f);
        assertEquals(0.0f, massData.inertia.cz.x, 1.0e-2f);
        assertEquals(0.0f, massData.inertia.cz.y, 1.0e-2f);
    }

    private static b3MassData sphereBodyMass(b3Vec3[] centers, float radius, float density) {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.density = density;
            for (b3Vec3 center : centers) {
                b3CreateSphereShape(body, shapeDef, new b3Sphere(center, radius));
            }
            b3Body_ApplyMassFromShapes(body);
            return b3Body_GetMassData(body);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void assertVecEquals(b3Vec3 expected, b3Vec3 actual, float tolerance) {
        assertEquals(expected.x, actual.x, tolerance);
        assertEquals(expected.y, actual.y, tolerance);
        assertEquals(expected.z, actual.z, tolerance);
    }
}
