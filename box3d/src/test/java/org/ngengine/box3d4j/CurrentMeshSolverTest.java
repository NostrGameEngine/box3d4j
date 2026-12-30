package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Contact_GetData;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.List;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentMeshSolverTest {
    @Test
    void nativeMeshSolverManifoldsMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeMeshSolverManifoldsMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    @Test
    void mixedConvexAndMeshBatchesMatchWithOneWorker() throws Exception {
        verify(1, true);
    }

    @Test
    void mixedConvexAndMeshBatchesMatchWithFourWorkers() throws Exception {
        verify(4, true);
    }

    private void verify(int workers) throws Exception {
        verify(workers, false);
    }

    private void verify(int workers, boolean mixed) throws Exception {
        ByteBuffer bytes;
        try (InputStream input = getClass().getResourceAsStream(
                mixed ? "mixed-mesh-solver.bin.gz" : "mesh-solver.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        int scenes = mixed ? 12 : 36;
        assertEquals(scenes, bytes.getInt());
        int manifolds = 0;
        int points = 0;
        int maximumCache = 0;
        for (int sample = 0; sample < scenes; sample++) {
            assertEquals(sample, bytes.getInt());
            int terrain = bytes.getInt();
            b3BodyDef groundDef = b3DefaultBodyDef();
            transform(bytes, groundDef);
            byte[] blob = new byte[bytes.getInt()];
            bytes.get(blob);
            b3Vec3 scale = terrain == 0 ? vector(bytes) : null;
            boolean speculative = bytes.getInt() != 0;
            int kind = bytes.getInt();
            float radius = bytes.getFloat();
            b3WorldDef definition = b3DefaultWorldDef();
            definition.enableSleep = false;
            definition.enableContinuous = false;
            definition.gravity = new b3Vec3(0, -10, 0);
            definition.workerCount = workers;
            b3WorldId world = B3.b3CreateWorld(definition);
            try {
                b3SurfaceMaterial[] materials = new b3SurfaceMaterial[3];
                for (int i = 0; i < 3; i++) {
                    materials[i] = b3DefaultSurfaceMaterial();
                    materials[i].friction = .125f * (i + 1);
                    materials[i].restitution = .25f * (i % 3);
                    materials[i].rollingResistance = .0625f * i;
                    materials[i].tangentVelocity = new b3Vec3(.125f * i, 0, -.25f * i);
                    materials[i].userMaterialId = 10 + i;
                }
                b3ShapeDef shape = b3DefaultShapeDef();
                shape.materials = materials;
                shape.materialCount = 3;
                shape.enableSpeculativeContact = speculative;
                shape.filter.categoryBits = mixed ? 2 : 1;
                shape.filter.maskBits = mixed ? 4 : 2;
                b3BodyId ground = b3CreateBody(world, groundDef);
                if (terrain == 0) {
                    b3CreateMeshShape(ground, shape, B3MeshFormat.read(blob), scale);
                } else if (terrain == 1) {
                    b3CreateHeightFieldShape(ground, shape, B3HeightFieldFormat.read(blob));
                } else {
                    b3CreateBakedCompoundShape(ground, shape, B3CompoundFormat.read(blob));
                }
                if (mixed) {
                    b3ShapeDef floor = b3DefaultShapeDef();
                    floor.baseMaterial = materials[0].copy();
                    floor.filter.categoryBits = 1;
                    floor.filter.maskBits = 4;
                    b3CreateHullShape(ground, floor,
                            b3MakeOffsetBoxHull(4, .125f, 4, new b3Vec3(0, -.125f, 0)).base);
                }
                assertEquals(16, bytes.getInt());
                b3BodyId[] bodies = new b3BodyId[16];
                for (int i = 0; i < bodies.length; i++) {
                    b3BodyDef body = b3DefaultBodyDef();
                    body.type = b3_dynamicBody;
                    body.enableSleep = false;
                    transform(bytes, body);
                    body.linearVelocity = vector(bytes);
                    body.angularVelocity = vector(bytes);
                    bodies[i] = b3CreateBody(world, body);
                    b3ShapeDef convex = b3DefaultShapeDef();
                    convex.materials = new b3SurfaceMaterial[] { materials[2] };
                    convex.materialCount = 1;
                    convex.enableSpeculativeContact = speculative;
                    convex.filter.categoryBits = mixed ? 4 : 2;
                    convex.filter.maskBits = mixed ? (i < 3 ? 1 : 2) : 1;
                    if (kind == 0) {
                        b3CreateSphereShape(bodies[i], convex,
                                new b3Sphere(new b3Vec3(.0625f, 0, -.125f), radius));
                    } else if (kind == 1) {
                        b3CreateCapsuleShape(bodies[i], convex,
                                new b3Capsule(new b3Vec3(-.25f, 0, 0), new b3Vec3(.375f, .125f, .25f),
                                        radius));
                    } else {
                        b3CreateHullShape(bodies[i], convex, b3MakeOffsetBoxHull(radius, .25f, radius,
                                new b3Vec3(.0625f, 0, -.125f)).base);
                    }
                }
                int substeps = bytes.getInt();
                for (int frame = 0; frame < (mixed ? 16 : 32); frame++) {
                    b3World_Step(world, 1f / 60, substeps);
                    String context = "sample=" + sample + " frame=" + frame;
                    for (int i = 0; i < bodies.length; i++) {
                        int[] state = B3WorldPort.getBodyStateBitsForTest(world, i + 1);
                        for (int field = 0; field < state.length; field++) {
                            assertEquals(bytes.getInt(), state[field],
                                    context + " body=" + i + " state[" + field + "]");
                        }
                        b3Matrix3 inertia = b3Body_GetWorldInverseRotationalInertia(bodies[i]);
                        assertVector(bytes, inertia.cx, context + " inertia.cx");
                        assertVector(bytes, inertia.cy, context + " inertia.cy");
                        assertVector(bytes, inertia.cz, context + " inertia.cz");
                    }
                    List<b3ContactId> contacts = B3WorldPort.getContactsForTest(world);
                    assertEquals(bytes.getInt(), contacts.size(), context + " contacts");
                    for (b3ContactId contact : contacts) {
                        int[] state = B3WorldPort.getMeshContactStateForTest(contact, kind);
                        int[] expectedState = new int[state.length];
                        for (int field = 0; field < state.length; field++) {
                            expectedState[field] = bytes.getInt();
                            if (field < 3 || field >= 9) {
                                assertEquals(expectedState[field], state[field],
                                        context + " state[" + field + "]");
                            }
                        }
                        maximumCache = Math.max(maximumCache, state[9]);
                        b3ContactData data = b3Contact_GetData(contact);
                        assertEquals(bytes.getInt(), data.manifoldCount, context + " manifolds");
                        manifolds += data.manifoldCount;
                        for (int m = 0; m < data.manifoldCount; m++) {
                            b3Manifold manifold = data.manifolds[m];
                            assertVector(bytes, manifold.normal, context + " normal");
                            assertFloat(bytes, manifold.twistImpulse, context + " twist");
                            assertVector(bytes, manifold.frictionImpulse, context + " friction");
                            assertVector(bytes, manifold.rollingImpulse, context + " rolling");
                            assertEquals(bytes.getInt(), manifold.pointCount, context + " points");
                            points += manifold.pointCount;
                            for (int p = 0; p < manifold.pointCount; p++) {
                                b3ManifoldPoint point = manifold.points[p];
                                String pointContext = context + " manifold=" + m + " point=" + p;
                                assertVector(bytes, point.anchorA, pointContext + " anchorA");
                                assertVector(bytes, point.anchorB, pointContext + " anchorB");
                                assertFloat(bytes, point.separation, pointContext + " separation");
                                assertFloat(bytes, point.normalImpulse, pointContext + " impulse");
                                assertFloat(bytes, point.totalNormalImpulse, pointContext + " total");
                                assertFloat(bytes, point.normalVelocity, pointContext + " velocity");
                                assertFloat(bytes, point.baseSeparation, pointContext + " baseSeparation");
                                assertEquals(bytes.getInt(), point.featureId, pointContext + " feature");
                                assertEquals(bytes.getInt(), point.triangleIndex, pointContext + " triangle");
                                assertEquals(bytes.getInt() != 0, point.persisted,
                                        pointContext + " persisted");
                            }
                        }
                        for (int field = 3; field < 9; field++) {
                            assertEquals(expectedState[field], state[field],
                                    context + " material[" + field + "]");
                        }
                    }
                }
            } finally {
                b3DestroyWorld(world);
            }
        }
        if (B3.b3IsDoublePrecision()) {
            assertEquals(mixed ? 2630 : 21936, manifolds);
            assertEquals(mixed ? 6634 : 63741, points);
        } else {
            assertEquals(mixed ? 2630 : 21914, manifolds);
            assertEquals(mixed ? 6637 : 63707, points);
        }
        assertEquals(mixed ? 126 : 142, maximumCache);
        assertFalse(bytes.hasRemaining());
    }

    private static void transform(ByteBuffer bytes, b3BodyDef body) {
        body.position = B3.b3IsDoublePrecision()
                ? new b3Pos(bytes.getDouble(), bytes.getDouble(), bytes.getDouble())
                : new b3Pos(vector(bytes));
        body.rotation = new b3Quat(vector(bytes), bytes.getFloat());
    }

    private static b3Vec3 vector(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }

    private static void assertVector(ByteBuffer bytes, b3Vec3 vector, String context) {
        assertFloat(bytes, vector.x, context + ".x");
        assertFloat(bytes, vector.y, context + ".y");
        assertFloat(bytes, vector.z, context + ".z");
    }

    private static void assertFloat(ByteBuffer bytes, float value, String context) {
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(value), context);
    }
}
