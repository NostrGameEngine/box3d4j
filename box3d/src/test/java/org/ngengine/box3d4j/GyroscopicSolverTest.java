package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_ApplyTorque;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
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

final class GyroscopicSolverTest {
    @Test
    void nativeRotatedInertiaTrajectoriesMatchWithOneWorker() throws Exception {
        verifyTrajectories(1);
    }

    @Test
    void nativeRotatedInertiaTrajectoriesMatchWithFourWorkers() throws Exception {
        verifyTrajectories(4);
    }

    private void verifyTrajectories(int workers) throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("gyroscopic-solver-native.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        assertEquals(1, fixture.getInt());
        assertEquals(0, fixture.getInt());
        assertEquals(.2f, fixture.getFloat());
        int bodyCount = fixture.getInt();
        assertEquals(32, bodyCount);
        b3WorldDef definition = b3DefaultWorldDef();
        definition.gravity = new b3Vec3();
        definition.enableSleep = false;
        definition.enableContinuous = false;
        definition.workerCount = workers;
        b3WorldId world = b3CreateWorld(definition);
        try {
            b3BodyId[] bodies = new b3BodyId[bodyCount];
            for (int i = 0; i < bodyCount; i++) {
                b3BodyDef body = b3DefaultBodyDef();
                body.type = b3_dynamicBody;
                body.position = new b3Pos(vector(fixture));
                body.rotation = new b3Quat(vector(fixture), fixture.getFloat());
                body.linearVelocity = vector(fixture);
                body.angularVelocity = vector(fixture);
                body.linearDamping = fixture.getFloat();
                body.angularDamping = fixture.getFloat();
                body.enableSleep = false;
                b3MassData mass = new b3MassData();
                mass.mass = fixture.getFloat();
                mass.center = vector(fixture);
                mass.inertia = new b3Matrix3(vector(fixture), vector(fixture), vector(fixture));
                bodies[i] = b3CreateBody(world, body);
                b3Body_SetMassData(bodies[i], mass);
            }
            int frames = fixture.getInt();
            assertEquals(64, frames);
            int storeGeneration = -1;
            b3Vec3 torque = new b3Vec3(.125f, -.25f, .375f);
            for (int frame = 0; frame < frames; frame++) {
                for (b3BodyId body : bodies) {
                    b3Body_ApplyTorque(body, torque, false);
                }
                b3World_Step(world, 1f / 60, 4);
                if (B3WorldPort.solverBackendId().equals("simd")) {
                    assertTrue(B3WorldPort.usedPersistentBodyStoreForTest(world));
                    int generation = B3WorldPort.solverBodyStoreGenerationForTest(world);
                    if (storeGeneration < 0) {
                        storeGeneration = generation;
                    } else {
                        assertEquals(storeGeneration, generation,
                                "persistent storage grew during a fixed-size simulation");
                    }
                }
                for (int body = 0; body < bodyCount; body++) {
                    b3Vec3 position = B3.b3ToVec3(b3Body_GetPosition(bodies[body]));
                    b3Quat rotation = b3Body_GetRotation(bodies[body]);
                    b3Vec3 linear = b3Body_GetLinearVelocity(bodies[body]);
                    b3Vec3 angular = b3Body_GetAngularVelocity(bodies[body]);
                    float[] state = { position.x, position.y, position.z, rotation.v.x, rotation.v.y,
                            rotation.v.z, rotation.s,
                            linear.x, linear.y, linear.z, angular.x, angular.y, angular.z };
                    for (int field = 0; field < state.length; field++) {
                        int expected = fixture.getInt();
                        int actual = Float.floatToRawIntBits(state[field]);
                        if (expected != actual) {
                            fail("frame=" + frame + " body=" + body + " field=" + field
                                    + " expected=" + Integer.toHexString(expected) + " actual="
                                    + Integer.toHexString(actual));
                        }
                    }
                }
            }
            assertFalse(fixture.hasRemaining());
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static b3Vec3 vector(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }
}
