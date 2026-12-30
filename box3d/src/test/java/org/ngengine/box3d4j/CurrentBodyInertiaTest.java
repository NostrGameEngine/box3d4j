package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_ApplyTorque;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetMaxExtent;
import static org.ngengine.box3d4j.B3.b3Body_GetMaxExtentOrigin;
import static org.ngengine.box3d4j.B3.b3Body_GetMinExtent;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentBodyInertiaTest {
    @Test
    void nativeIsotropicClassificationIncludesThresholdNeighborsAndFixedRotation() throws Exception {
        ByteBuffer bytes = fixture("inertia.bin.gz");
        assertEquals(1280, bytes.getInt());
        for (int sample = 0; sample < 1280; sample++) {
            b3WorldDef definition = b3DefaultWorldDef();
            definition.isotropicInertiaTolerance = bytes.getFloat();
            boolean fixed = bytes.getInt() != 0;
            b3Matrix3 inertia = matrix(bytes);
            float tolerance = bytes.getFloat();
            b3Matrix3 expectedInertia = matrix(bytes);
            boolean enabled = bytes.getInt() != 0;
            assertEquals(enabled,
                    !fixed && B3BodyInertia.requiresGyroscopicTorque(expectedInertia, tolerance),
                    "formula " + sample);
            b3WorldId world = B3.b3CreateWorld(definition);
            try {
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                body.fixedRotation = fixed;
                b3BodyId id = b3CreateBody(world, body);
                b3MassData mass = new b3MassData();
                mass.mass = 1;
                mass.center = new b3Vec3(.1f, -.2f, .3f);
                mass.inertia = inertia;
                b3Body_SetMassData(id, mass);
                b3Matrix3 actual = b3Body_GetMassData(id).inertia;
                assertVector(expectedInertia.cx, actual.cx);
                assertVector(expectedInertia.cy, actual.cy);
                assertVector(expectedInertia.cz, actual.cz);
                assertEquals(enabled, B3WorldPort.isBodyGyroEnabledForTest(id), "body " + sample);
            } finally {
                b3DestroyWorld(world);
            }
        }
        assertFalse(bytes.hasRemaining());
    }

    @Test
    void nativeMixedGyroscopicTrajectoriesMatchWithOneWorker() throws Exception {
        trajectories(1);
    }

    @Test
    void nativeMixedGyroscopicTrajectoriesMatchWithFourWorkers() throws Exception {
        trajectories(4);
    }

    private void trajectories(int workers) throws Exception {
        ByteBuffer bytes = fixture("gyro-trajectory.bin.gz");
        assertEquals(3, bytes.getInt());
        for (int sample = 0; sample < 3; sample++) {
            assertEquals(sample, bytes.getInt());
            b3WorldDef definition = b3DefaultWorldDef();
            definition.gravity = new b3Vec3();
            definition.enableSleep = false;
            definition.enableContinuous = false;
            definition.isotropicInertiaTolerance = bytes.getFloat();
            definition.workerCount = workers;
            b3WorldId world = B3.b3CreateWorld(definition);
            try {
                int count = bytes.getInt();
                assertEquals(32, count);
                b3BodyId[] bodies = new b3BodyId[count];
                for (int i = 0; i < count; i++) {
                    b3BodyDef body = b3DefaultBodyDef();
                    body.type = b3_dynamicBody;
                    body.position = new b3Pos(vector(bytes));
                    body.rotation = new b3Quat(vector(bytes), bytes.getFloat());
                    body.linearVelocity = vector(bytes);
                    body.angularVelocity = vector(bytes);
                    body.linearDamping = bytes.getFloat();
                    body.angularDamping = bytes.getFloat();
                    body.enableSleep = false;
                    b3MassData mass = new b3MassData();
                    mass.mass = bytes.getFloat();
                    mass.center = vector(bytes);
                    mass.inertia = matrix(bytes);
                    bodies[i] = b3CreateBody(world, body);
                    b3Body_SetMassData(bodies[i], mass);
                }
                int frames = bytes.getInt();
                assertEquals(64, frames);
                int generation = -1;
                for (int frame = 0; frame < frames; frame++) {
                    for (b3BodyId body : bodies) {
                        b3Body_ApplyTorque(body, new b3Vec3(.125f, -.25f, .375f), false);
                    }
                    b3World_Step(world, 1f / 60, 4);
                    if (B3WorldPort.solverBackendId().equals("simd")) {
                        assertTrue(B3WorldPort.usedPersistentBodyStoreForTest(world));
                        int current = B3WorldPort.solverBodyStoreGenerationForTest(world);
                        if (generation < 0) {
                            generation = current;
                        } else {
                            assertEquals(generation, current);
                        }
                    }
                    for (int body = 0; body < count; body++) {
                        b3Vec3 p = B3.b3ToVec3(b3Body_GetPosition(bodies[body]));
                        b3Quat q = b3Body_GetRotation(bodies[body]);
                        b3Vec3 v = b3Body_GetLinearVelocity(bodies[body]);
                        b3Vec3 w = b3Body_GetAngularVelocity(bodies[body]);
                        float[] state = { p.x, p.y, p.z, q.v.x, q.v.y, q.v.z, q.s, v.x, v.y, v.z, w.x, w.y,
                                w.z };
                        for (int field = 0; field < state.length; field++) {
                            int expected = bytes.getInt();
                            int actual = Float.floatToRawIntBits(state[field]);
                            if (expected != actual) {
                                fail("sample=" + sample + " frame=" + frame + " body=" + body + " field="
                                        + field
                                        + " expected=" + Integer.toHexString(expected) + " actual="
                                        + Integer.toHexString(actual));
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

    @Test
    void nativeExtentsMatchForMassRecomputationAndExplicitCenters() throws Exception {
        ByteBuffer bytes = fixture("body-extents.bin.gz");
        assertEquals(108, bytes.getInt());
        for (int sample = 0; sample < 108; sample++) {
            assertEquals(sample, bytes.getInt());
            b3BodyDef body = b3DefaultBodyDef();
            body.type = bytes.getInt();
            boolean fixed = bytes.getInt() != 0;
            body.fixedRotation = fixed;
            b3WorldId world = B3.b3CreateWorld(b3DefaultWorldDef());
            try {
                b3BodyId id = b3CreateBody(world, body);
                int count = bytes.getInt();
                for (int i = 0; i < count; i++) {
                    int kind = bytes.getInt();
                    b3ShapeDef shape = b3DefaultShapeDef();
                    shape.density = bytes.getFloat();
                    if (kind == 1) {
                        b3CreateSphereShape(id, shape, new b3Sphere(vector(bytes), bytes.getFloat()));
                    } else if (kind == 2) {
                        b3CreateCapsuleShape(id, shape,
                                new b3Capsule(vector(bytes), vector(bytes), bytes.getFloat()));
                    } else if (kind == 3) {
                        b3Vec3 h = vector(bytes);
                        b3Vec3 center = vector(bytes);
                        b3CreateHullShape(id, shape, b3MakeOffsetBoxHull(h.x, h.y, h.z, center).base);
                    } else if (kind == 4) {
                        b3Vec3 scale = vector(bytes);
                        b3CreateMeshShape(id, shape, B3MeshFormat.read(blob(bytes)), scale);
                    } else {
                        b3CreateBakedCompoundShape(id, shape, B3CompoundFormat.read(blob(bytes)));
                    }
                }
                assertExtents(bytes, id, sample, "shapes");
                b3MassData mass = new b3MassData();
                mass.mass = 2;
                mass.center = vector(bytes);
                mass.inertia = new b3Matrix3(new b3Vec3(1, 0, 0), new b3Vec3(0, 2, 0), new b3Vec3(0, 0, 3));
                b3Body_SetMassData(id, mass);
                assertExtents(bytes, id, sample, "explicit mass");
                b3Body_ApplyMassFromShapes(id);
                assertExtents(bytes, id, sample, "recomputed mass");
                b3Vec3 extent = b3Body_GetMaxExtent(id);
                extent.x = Float.NaN;
                assertTrue(Float.isFinite(b3Body_GetMaxExtent(id).x));
            } finally {
                b3DestroyWorld(world);
            }
        }
        assertFalse(bytes.hasRemaining());
    }

    private static void assertExtents(ByteBuffer bytes, b3BodyId id, int sample, String stage) {
        assertEquals(bytes.getInt(), Float.floatToRawIntBits(b3Body_GetMinExtent(id)), sample + " " + stage);
        assertVector(vector(bytes), b3Body_GetMaxExtent(id));
        assertVector(vector(bytes), b3Body_GetMaxExtentOrigin(id));
    }

    private static void assertVector(b3Vec3 expected, b3Vec3 actual) {
        assertEquals(Float.floatToRawIntBits(expected.x), Float.floatToRawIntBits(actual.x));
        assertEquals(Float.floatToRawIntBits(expected.y), Float.floatToRawIntBits(actual.y));
        assertEquals(Float.floatToRawIntBits(expected.z), Float.floatToRawIntBits(actual.z));
    }

    private static ByteBuffer fixture(String name) throws Exception {
        try (InputStream input = CurrentBodyInertiaTest.class.getResourceAsStream(name)) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                return ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
    }

    private static byte[] blob(ByteBuffer bytes) {
        byte[] result = new byte[bytes.getInt()];
        bytes.get(result);
        return result;
    }

    private static b3Vec3 vector(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }

    private static b3Matrix3 matrix(ByteBuffer bytes) {
        return new b3Matrix3(vector(bytes), vector(bytes), vector(bytes));
    }
}
