package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentContactEquationsTest {
    @Test
    void nativeContactEquationsMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeContactEquationsMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer bytes;
        try (InputStream input = getClass().getResourceAsStream("contact-equations.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        assertEquals(96, bytes.getInt());
        for (int sample = 0; sample < 96; sample++) {
            assertEquals(sample, bytes.getInt());
            b3WorldDef definition = b3DefaultWorldDef();
            definition.gravity = new b3Vec3(0, -10, 0);
            definition.enableSleep = false;
            definition.enableContinuous = false;
            definition.workerCount = workers;
            definition.restitutionIterations = bytes.getInt();
            definition.enableRestitutionPropagation = bytes.getInt() != 0;
            int count = bytes.getInt();
            int kind = bytes.getInt();
            float restitution = bytes.getFloat();
            int substeps = bytes.getInt();
            boolean hitEvents = bytes.getInt() != 0;
            b3WorldId world = B3.b3CreateWorld(definition);
            try {
                b3BodyDef groundDef = b3DefaultBodyDef();
                groundDef.position.y = -.5f;
                b3BodyId ground = b3CreateBody(world, groundDef);
                b3ShapeDef shape = b3DefaultShapeDef();
                shape.baseMaterial.friction = (sample & 32) != 0 ? .25f : 0;
                shape.baseMaterial.rollingResistance = (sample & 64) != 0 ? .125f : 0;
                shape.enableHitEvents = hitEvents;
                b3CreateHullShape(ground, shape, b3MakeBoxHull(24, .5f, 4).base);
                shape.baseMaterial.restitution = restitution;
                b3BodyId[] bodies = new b3BodyId[count];
                for (int i = 0; i < count; i++) {
                    b3BodyDef body = b3DefaultBodyDef();
                    body.type = b3_dynamicBody;
                    body.enableSleep = false;
                    body.position = new b3Pos(-14f + 4f * i, 1f + .0625f * i, 0);
                    body.linearVelocity = new b3Vec3(.125f * (sample % 3), -5, .25f * (i % 3));
                    body.angularVelocity = new b3Vec3(.125f * (i % 3), .25f * (sample % 3), .0625f * i);
                    body.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, .0625f * (i % 5));
                    bodies[i] = b3CreateBody(world, body);
                    if (kind == 0) {
                        b3CreateSphereShape(bodies[i], shape, new b3Sphere(b3Vec3_zero, .5f));
                    } else if (kind == 1) {
                        b3CreateCapsuleShape(bodies[i], shape,
                                new b3Capsule(new b3Vec3(0, -.25f, 0), new b3Vec3(0, .25f, 0), .25f));
                    } else {
                        b3CreateHullShape(bodies[i], shape, b3MakeBoxHull(.375f, .5f, .625f).base);
                    }
                }
                for (int frame = 0; frame < 64; frame++) {
                    b3World_Step(world, 1f / 60, substeps);
                    String context = "sample=" + sample + " frame=" + frame;
                    for (int i = 0; i < count; i++) {
                        int[] state = B3WorldPort.getBodyStateBitsForTest(world, i + 1);
                        for (int field = 0; field < state.length; field++) {
                            assertEquals(bytes.getInt(), state[field],
                                    context + " body=" + i + " field=" + field);
                        }
                    }
                    assertEquals(bytes.getInt(), b3World_GetContactEvents(world).hitCount, context + " hits");
                    b3ContactData[] contacts = new b3ContactData[16];
                    int contactCount = b3Body_GetContactData(bodies[0], contacts, contacts.length);
                    assertEquals(bytes.getInt(), contactCount, context + " contacts");
                    for (int i = 0; i < contactCount; i++) {
                        assertEquals(bytes.getInt(), contacts[i].manifoldCount, context + " manifolds");
                        for (b3Manifold manifold : contacts[i].manifolds) {
                            assertVector(bytes, manifold.normal, context + " normal");
                            assertFloat(bytes, manifold.twistImpulse, context + " twist");
                            assertVector(bytes, manifold.frictionImpulse, context + " friction");
                            assertVector(bytes, manifold.rollingImpulse, context + " rolling");
                            assertEquals(bytes.getInt(), manifold.pointCount, context + " points");
                            for (int p = 0; p < manifold.pointCount; p++) {
                                assertFloat(bytes, manifold.points[p].normalImpulse,
                                        context + " impulse=" + p);
                                assertFloat(bytes, manifold.points[p].totalNormalImpulse,
                                        context + " total=" + p);
                                assertFloat(bytes, manifold.points[p].normalVelocity,
                                        context + " velocity=" + p);
                            }
                        }
                    }
                }
            } finally {
                b3DestroyWorld(world);
            }
        }
        assertFalse(bytes.hasRemaining());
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
