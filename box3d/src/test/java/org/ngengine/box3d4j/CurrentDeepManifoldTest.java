package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CollideHullAndCapsule;
import static org.ngengine.box3d4j.B3.b3CollideTriangleAndCapsule;
import static org.ngengine.box3d4j.B3.b3GetMaxManifoldPoints;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3_featureTriangleFace;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Analytic current native face contacts for segments that cross a triangle or lie inside a hull.
 */
final class CurrentDeepManifoldTest {
    @Test
    void MaxPointCountTest() {
        assertEquals(new b3Manifold().points.length, b3GetMaxManifoldPoints());
    }

    @Test
    void CapsuleTriangleFaceDeepTest() {
        b3Vec3[] triangle = { new b3Vec3(-3, 0, -2), new b3Vec3(0, 0, 4), new b3Vec3(3, 0, -2) };
        int contacts = 0;
        for (float yaw : new float[] { 0, 0.6f, 1.2f, 1.8f, 2.4f }) {
            for (float tilt : new float[] { 0.06f, 0.1f, 0.15f }) {
                for (float radius : new float[] { 0.05f, 0.1f, 0.2f }) {
                    float cosine = (float) StrictMath.cos(tilt);
                    b3Vec3 axis = new b3Vec3(cosine * (float) StrictMath.cos(yaw),
                            (float) StrictMath.sin(tilt), cosine * (float) StrictMath.sin(yaw));
                    b3Vec3 center = new b3Vec3(0, 0.01f, 0);
                    b3Vec3 c1 = b3MulAdd(center, -1, axis);
                    b3Vec3 c2 = b3MulAdd(center, 1, axis);
                    b3LocalManifold manifold = new b3LocalManifold(8);
                    b3CollideTriangleAndCapsule(manifold, 8, triangle, new b3Capsule(c1, c2, radius),
                            new b3SimplexCache());
                    assertEquals(2, manifold.pointCount);
                    assertEquals(b3_featureTriangleFace, manifold.feature);
                    normal(manifold);
                    float minimum = b3MinFloat(manifold.points[0].separation, manifold.points[1].separation);
                    float maximum = b3MaxFloat(manifold.points[0].separation, manifold.points[1].separation);
                    assertEquals(b3MinFloat(c1.y, c2.y) - radius, minimum, 1e-5f);
                    assertEquals(b3MaxFloat(c1.y, c2.y) - radius, maximum, 1e-5f);
                    assertTrue(minimum < 0);
                    ++contacts;
                }
            }
        }
        assertEquals(45, contacts);
    }

    @Test
    void HullCapsuleFaceDeepTest() {
        b3HullData hull = b3MakeCubeHull(0.5f).base;
        int contacts = 0;
        for (float y : new float[] { 0.1f, 0.2f, 0.3f, 0.4f, 0.45f }) {
            for (float yaw : new float[] { 0, 0.4f, 0.8f, 1.2f }) {
                for (float radius : new float[] { 0.1f, 0.15f, 0.2f }) {
                    for (float x : new float[] { -0.1f, 0, 0.1f }) {
                        b3Vec3 direction = new b3Vec3((float) StrictMath.cos(yaw), 0,
                                (float) StrictMath.sin(yaw));
                        b3Vec3 center = new b3Vec3(x, y, 0);
                        b3Capsule capsule = new b3Capsule(b3MulAdd(center, -0.3f, direction),
                                b3MulAdd(center, 0.3f, direction), radius);
                        b3LocalManifold manifold = new b3LocalManifold(8);
                        b3CollideHullAndCapsule(manifold, 8, hull, capsule, b3Transform_identity,
                                new b3SimplexCache());
                        assertEquals(2, manifold.pointCount);
                        normal(manifold);
                        float expected = (y - 0.5f) - radius;
                        assertEquals(expected, manifold.points[0].separation, 1e-5f);
                        assertEquals(expected, manifold.points[1].separation, 1e-5f);
                        assertTrue(expected < 0);
                        ++contacts;
                    }
                }
            }
        }
        assertEquals(180, contacts);
    }

    private static void normal(b3LocalManifold manifold) {
        assertEquals(0, manifold.normal.x, 1e-5f);
        assertEquals(1, manifold.normal.y, 1e-5f);
        assertEquals(0, manifold.normal.z, 1e-5f);
    }
}
