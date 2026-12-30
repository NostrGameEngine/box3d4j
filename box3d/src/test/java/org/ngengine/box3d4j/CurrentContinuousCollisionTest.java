package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3Mat3_identity;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_SetCustomFilterCallback;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentContinuousCollisionTest {
    @Test
    void nativeImpactGravityLocksFlagsAndShapeSpeedMatchWithOneWorker() throws Exception {
        verify(1);
    }

    @Test
    void nativeImpactGravityLocksFlagsAndShapeSpeedMatchWithFourWorkers() throws Exception {
        verify(4);
    }

    private void verify(int workers) throws Exception {
        ByteBuffer bytes;
        try (InputStream input = getClass().getResourceAsStream("ccd.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        assertEquals(192, bytes.getInt());
        for (int sample = 0; sample < 192; sample++) {
            assertEquals(sample, bytes.getInt());
            b3WorldDef definition = b3DefaultWorldDef();
            definition.gravity = vector(bytes);
            definition.enableSleep = false;
            definition.workerCount = workers;
            b3WorldId world = B3.b3CreateWorld(definition);
            try {
                b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
                b3ShapeDef shape = b3DefaultShapeDef();
                b3CreateHullShape(ground, shape, b3MakeBoxHull(20, .1f, 20).base);
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                body.position = new b3Pos(vector(bytes));
                body.rotation = new b3Quat(vector(bytes), bytes.getFloat());
                body.linearVelocity = vector(bytes);
                body.angularVelocity = vector(bytes);
                body.safetyFactor = bytes.getFloat();
                body.isBullet = bytes.getInt() != 0;
                body.allowFastRotation = true;
                body.fixedRotation = bytes.getInt() != 0;
                int kind = bytes.getInt();
                b3BodyId id = b3CreateBody(world, body);
                if (kind == 0) {
                    b3CreateSphereShape(id, shape, new b3Sphere(new b3Vec3(-.5f, 0, .25f), .25f));
                } else if (kind == 1) {
                    b3CreateCapsuleShape(id, shape,
                            new b3Capsule(new b3Vec3(-.5f, -.5f, .25f), new b3Vec3(-.5f, .5f, .25f), .25f));
                } else {
                    b3CreateHullShape(id, shape,
                            b3MakeOffsetBoxHull(.5f, .25f, .375f, new b3Vec3(-.5f, 0, .25f)).base);
                }
                float dt = bytes.getFloat();
                int substeps = bytes.getInt();
                for (int frame = 0; frame < 2; frame++) {
                    b3World_Step(world, dt, substeps);
                    int[] state = B3WorldPort.getBodyStateBitsForTest(world, 1);
                    for (int field = 0; field < state.length; field++) {
                        assertEquals(bytes.getInt(), state[field],
                                "sample=" + sample + " frame=" + frame + " field=" + field);
                    }
                    int[] flags = B3WorldPort.getBodyFlagsForTest(id);
                    assertEquals(bytes.getInt(), flags[0], "cold body flags");
                    assertEquals(bytes.getInt(), flags[1], "body sim flags");
                    b3BodyEvents events = b3World_GetBodyEvents(world);
                    assertEquals(bytes.getInt(), events.moveCount);
                    b3WorldTransform transform = events.moveEvents[0].transform;
                    assertVector(bytes, B3.b3ToVec3(transform.p));
                    assertVector(bytes, transform.q.v);
                    assertEquals(bytes.getInt(), Float.floatToRawIntBits(transform.q.s));
                    if (frame == 0) {
                        // Moving away on the following step must clear the previous impact diagnostics.
                        b3Body_SetTransform(id, new b3Pos(100, 2, 0), b3Quat_identity);
                        b3Body_SetLinearVelocity(id, new b3Vec3());
                        b3Body_SetAngularVelocity(id, new b3Vec3());
                    }
                }
            } finally {
                b3DestroyWorld(world);
            }
        }
        assertEquals(16, bytes.getInt());
        for (int sample = 0; sample < 16; sample++) {
            assertEquals(sample, bytes.getInt());
            float safety = bytes.getFloat();
            b3WorldDef definition = b3DefaultWorldDef();
            definition.gravity = new b3Vec3();
            definition.enableSleep = false;
            definition.workerCount = workers;
            b3WorldId world = B3.b3CreateWorld(definition);
            try {
                List<Long> calls = Collections.synchronizedList(new ArrayList<>());
                b3World_SetCustomFilterCallback(world, (b3ShapeId a, b3ShapeId b, Object context) -> {
                    calls.add(((long) a.index1 << 32) | b.index1);
                    return false;
                }, null);
                b3ShapeDef shape = b3DefaultShapeDef();
                shape.enableCustomFiltering = true;
                b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
                b3CreateHullShape(ground, shape, b3MakeCubeHull(20).base);
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                body.position = new b3Pos(0, 2, 0);
                body.angularVelocity = new b3Vec3(0, 0, 2);
                body.safetyFactor = safety;
                b3BodyId id = b3CreateBody(world, body);
                b3CreateSphereShape(id, shape, new b3Sphere(new b3Vec3(), .25f));
                b3CreateSphereShape(id, shape, new b3Sphere(new b3Vec3(10, 0, 0), .25f));
                b3MassData mass = new b3MassData();
                mass.mass = 1;
                mass.inertia = b3Mat3_identity;
                b3Body_SetMassData(id, mass);
                calls.clear();
                b3World_Step(world, 1f / 20, 4);
                int count = bytes.getInt();
                List<Long> expected = new ArrayList<>();
                for (int i = 0; i < count; i++) {
                    expected.add(((long) bytes.getInt() << 32) | bytes.getInt());
                }
                if (workers > 1) {
                    Collections.sort(expected);
                    Collections.sort(calls);
                }
                assertEquals(expected, calls, "per-shape CCD filter, sample=" + sample);
            } finally {
                b3DestroyWorld(world);
            }
        }
        assertFalse(bytes.hasRemaining());
    }

    private static void assertVector(ByteBuffer bytes, b3Vec3 value) {
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(value.x));
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(value.y));
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(value.z));
    }

    private static b3Vec3 vector(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }
}
