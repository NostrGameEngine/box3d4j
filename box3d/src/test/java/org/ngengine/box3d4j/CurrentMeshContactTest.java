package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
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
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.List;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentMeshContactTest {
    @Test
    void nativeMeshesHeightFieldsAndCompoundMeshesMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeMeshesHeightFieldsAndCompoundMeshesMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer bytes;
        try (InputStream input = getClass().getResourceAsStream("mesh-contact.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        assertEquals(96, bytes.getInt());
        int manifolds = 0;
        int points = 0;
        int maximumCache = 0;
        int maximumNativeCache = 0;
        for (int sample = 0; sample < 96; sample++) {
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
            definition.gravity = new b3Vec3();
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
                b3BodyId ground = b3CreateBody(world, groundDef);
                if (terrain == 0) {
                    b3CreateMeshShape(ground, shape, B3MeshFormat.read(blob), scale);
                } else if (terrain == 1) {
                    b3CreateHeightFieldShape(ground, shape, B3HeightFieldFormat.read(blob));
                } else {
                    b3CreateBakedCompoundShape(ground, shape, B3CompoundFormat.read(blob));
                }
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                body.enableSleep = false;
                body.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .0625f * (sample % 7));
                b3BodyId moving = b3CreateBody(world, body);
                shape.materials = new b3SurfaceMaterial[] { materials[2] };
                shape.materialCount = 1;
                if (kind == 0) {
                    b3CreateSphereShape(moving, shape, new b3Sphere(new b3Vec3(.0625f, 0, -.125f), radius));
                } else if (kind == 1) {
                    b3CreateCapsuleShape(moving, shape,
                            new b3Capsule(new b3Vec3(-.25f, 0, 0), new b3Vec3(.375f, .125f, .25f), radius));
                } else {
                    b3CreateHullShape(moving, shape,
                            b3MakeOffsetBoxHull(radius, .25f, radius, new b3Vec3(.0625f, 0, -.125f)).base);
                }
                for (int phase = 0; phase < 4; phase++) {
                    transform(bytes, body);
                    b3Body_SetTransform(moving, body.position, body.rotation);
                    b3World_Step(world, 0, 1);
                    String context = "sample=" + sample + " phase=" + phase;
                    List<b3ContactId> contacts = B3WorldPort.getContactsForTest(world);
                    assertEquals(bytes.getInt(), contacts.size(), context + " contacts");
                    for (b3ContactId contact : contacts) {
                        int[] state = B3WorldPort.getMeshContactStateForTest(contact, kind);
                        int start = bytes.position();
                        int nativeCache = bytes.getInt(start + 9 * Integer.BYTES);
                        bytes.position(start + 10 * Integer.BYTES);
                        for (int triangle = 0; triangle < nativeCache; triangle++) {
                            bytes.getInt();
                            if (kind == 2) {
                                bytes.position(bytes.position() + 5 * Integer.BYTES);
                            } else if (kind == 1) {
                                bytes.getInt();
                                int count = bytes.getInt();
                                bytes.position(bytes.position() + 2 * count * Integer.BYTES);
                            }
                        }
                        int[] expectedState = new int[(bytes.position() - start) / Integer.BYTES];
                        bytes.position(start);
                        for (int field = 0; field < expectedState.length; field++) {
                            expectedState[field] = bytes.getInt();
                        }
                        maximumCache = Math.max(maximumCache, state[9]);
                        maximumNativeCache = Math.max(maximumNativeCache, expectedState[9]);
                        assertEquals(expectedState.length, state.length, context + " cache fields");
                        for (int field = 0; field < state.length; field++) {
                            if (field < 3 || field >= 9) {
                                assertEquals(expectedState[field], state[field],
                                        context + " state[" + field + "]");
                            }
                        }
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
        assertEquals(437, manifolds);
        assertEquals(1176, points);
        assertTrue(maximumNativeCache > 512);
        assertEquals(maximumNativeCache, maximumCache);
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
