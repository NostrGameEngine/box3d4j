package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

/**
 * Replays every mutation in upstream test_restitution.c and checks every intermediate state.
 */
final class CurrentRestitutionTest {
    @Test
    void allFourteenNativeMeasurementsMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void allFourteenNativeMeasurementsMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer bytes;
        try (InputStream input = getClass().getResourceAsStream("restitution.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        assertEquals(0x52535436, bytes.getInt());
        assertEquals(14, bytes.getInt());
        b3WorldId world = null;
        List<b3BodyId> bodies = new ArrayList<>();
        int measurement = -1;
        int frame = 0;
        int worlds = 0;
        int steps = 0;
        try {
            while (true) {
                int operation = bytes.getInt();
                if (operation == 0) {
                    break;
                }
                if (operation == 1) {
                    assertNull(world);
                    b3WorldDef definition = b3DefaultWorldDef();
                    definition.gravity = vector(bytes);
                    definition.restitutionIterations = bytes.getInt();
                    definition.enableRestitutionPropagation = bytes.getInt() != 0;
                    definition.enableSleep = bytes.getInt() != 0;
                    definition.enableContinuous = bytes.getInt() != 0;
                    definition.isotropicInertiaTolerance = bytes.getFloat();
                    bytes.getInt(); // The native battery independently checks workers 1, 2 and 4.
                    definition.workerCount = workers;
                    world = B3.b3CreateWorld(definition);
                    bodies.clear();
                    frame = 0;
                    worlds++;
                } else if (operation == 2) {
                    b3DestroyWorld(world);
                    world = null;
                } else if (operation == 3) {
                    b3BodyDef body = b3DefaultBodyDef();
                    body.type = bytes.getInt();
                    body.position = new b3Pos(vector(bytes));
                    body.rotation = new b3Quat(vector(bytes), bytes.getFloat());
                    body.linearVelocity = vector(bytes);
                    body.angularVelocity = vector(bytes);
                    body.safetyFactor = bytes.getFloat();
                    body.enableSleep = bytes.getInt() != 0;
                    body.isBullet = bytes.getInt() != 0;
                    assertEquals(bodies.size() + 1, bytes.getInt());
                    bodies.add(b3CreateBody(world, body));
                } else if (operation == 4 || operation == 5) {
                    b3BodyId body = bodies.get(bytes.getInt() - 1);
                    b3ShapeDef shape = b3DefaultShapeDef();
                    shape.density = bytes.getFloat();
                    shape.baseMaterial.friction = bytes.getFloat();
                    shape.baseMaterial.restitution = bytes.getFloat();
                    shape.baseMaterial.rollingResistance = bytes.getFloat();
                    shape.baseMaterial.tangentVelocity = vector(bytes);
                    shape.enableHitEvents = bytes.getInt() != 0;
                    shape.enableSpeculativeContact = bytes.getInt() != 0;
                    if (operation == 4) {
                        byte[] blob = new byte[bytes.getInt()];
                        bytes.get(blob);
                        b3CreateHullShape(body, shape, B3HullFormat.read(blob));
                    } else {
                        b3CreateSphereShape(body, shape, new b3Sphere(vector(bytes), bytes.getFloat()));
                    }
                } else if (operation == 6) {
                    b3Body_SetLinearVelocity(bodies.get(bytes.getInt() - 1), vector(bytes));
                } else if (operation == 7) {
                    float dt = bytes.getFloat();
                    int substeps = bytes.getInt();
                    b3World_Step(world, dt, substeps);
                    assertEquals(bodies.size(), bytes.getInt());
                    for (int i = 0; i < bodies.size(); i++) {
                        String context = "measurement=" + measurement + " world=" + worlds + " frame=" + frame
                                + " body=" + i;
                        int[] state = B3WorldPort.getBodyStateBitsForTest(world, i);
                        for (int field = 0; field < state.length; field++) {
                            assertEquals(bytes.getInt(), state[field], context + " state[" + field + "]");
                        }
                        b3Matrix3 inertia = b3Body_GetWorldInverseRotationalInertia(bodies.get(i));
                        assertVector(bytes, inertia.cx, context + " inertia.cx");
                        assertVector(bytes, inertia.cy, context + " inertia.cy");
                        assertVector(bytes, inertia.cz, context + " inertia.cz");
                        assertEquals(bytes.getInt() != 0,
                                (B3WorldPort.getBodyFlagsForTest(bodies.get(i))[1] & 0x10) != 0,
                                context + " time of impact");
                        b3ContactData[] data = new b3ContactData[64];
                        int count = b3Body_GetContactData(bodies.get(i), data, data.length);
                        assertEquals(bytes.getInt(), count, context + " contacts");
                        List<b3ContactData> unmatched = new ArrayList<>();
                        for (int j = 0; j < count; j++) {
                            unmatched.add(data[j]);
                        }
                        for (int j = 0; j < count; j++) {
                            int a = bytes.getInt();
                            int b = bytes.getInt();
                            b3ContactData contact = null;
                            for (b3ContactData candidate : unmatched) {
                                if (candidate.shapeIdA.index1 == a && candidate.shapeIdB.index1 == b) {
                                    contact = candidate;
                                    break;
                                }
                            }
                            assertNotNull(contact, context + " pair=" + a + "," + b);
                            unmatched.remove(contact);
                            assertEquals(bytes.getInt(), contact.manifoldCount, context + " manifolds");
                            for (b3Manifold manifold : contact.manifolds) {
                                assertVector(bytes, manifold.normal, context + " normal");
                                assertEquals(bytes.getInt(), manifold.pointCount, context + " points");
                                for (int p = 0; p < manifold.pointCount; p++) {
                                    b3ManifoldPoint point = manifold.points[p];
                                    assertVector(bytes, point.anchorA, context + " anchorA=" + p);
                                    assertVector(bytes, point.anchorB, context + " anchorB=" + p);
                                    assertFloat(bytes, point.separation, context + " separation=" + p);
                                    assertFloat(bytes, point.baseSeparation, context + " base=" + p);
                                    assertEquals(bytes.getInt(), point.featureId, context + " feature=" + p);
                                    assertEquals(bytes.getInt() != 0, point.persisted,
                                            context + " persisted=" + p);
                                    assertFloat(bytes, point.normalImpulse, context + " impulse=" + p);
                                    assertFloat(bytes, point.totalNormalImpulse, context + " total=" + p);
                                    assertFloat(bytes, point.normalVelocity, context + " velocity=" + p);
                                }
                                assertFloat(bytes, manifold.twistImpulse, context + " twist");
                                assertVector(bytes, manifold.frictionImpulse, context + " friction");
                                assertVector(bytes, manifold.rollingImpulse, context + " rolling");
                            }
                        }
                    }
                    frame++;
                    steps++;
                } else if (operation == 8) {
                    assertNull(world);
                    assertEquals(++measurement, bytes.getInt());
                } else {
                    fail("unknown fixture operation " + operation);
                }
            }
            assertNull(world);
            assertEquals(13, measurement);
            assertEquals(bytes.getInt(), worlds);
            assertEquals(bytes.getInt(), steps);
            assertEquals(137, worlds);
            assertEquals(B3.b3IsDoublePrecision() ? 29989 : 29990, steps);
            assertFalse(bytes.hasRemaining());
        } finally {
            if (world != null) {
                b3DestroyWorld(world);
            }
        }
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
