package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_Enable;
import static org.ngengine.box3d4j.B3.b3Body_EnableSleep;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldInverseRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetFixedRotation;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3Body_SetType;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulMM;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Transpose;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Native BodySimLocatorTest scenarios, with final native hashes and one/four-worker schedules.
 */
final class CurrentBodyLifecycleTest {
    private static final long[] HASHES = B3.b3IsDoublePrecision()
            ? new long[] { 0xb2b35ce22624a188L, 0x3ad31ebf618e5d73L, 0xc32c508447da54d1L,
                    0xbf6fe0b733a58e0cL, 0xb07f2ed30dc56a2dL }
            : new long[] { 0xafe9e7baa78c53bcL, 0x9b6c18a71cccc834L, 0x18450bd89e82cd75L,
                    0x3ffb0c167e6c06bfL, 0x6e1700946895660aL };

    @Test
    void BodySimLocatorTest() {
        check(0);
    }

    @Test
    void nativeAwakeNeighborLifecycleMatches() {
        check(1);
    }

    @Test
    void nativeDestroyLifecycleMatches() {
        check(2);
    }

    @Test
    void nativeKinematicLifecycleMatches() {
        check(3);
    }

    @Test
    void nativeTransferLifecycleMatches() {
        check(4);
    }

    private static void check(int scene) {
        for (int workers : new int[] { 1, 4 }) {
            b3WorldDef def = b3DefaultWorldDef();
            def.workerCount = workers;
            b3WorldId world = b3CreateWorld(def);
            try {
                if (scene == 0) {
                    sleepWake(world);
                } else if (scene == 1) {
                    awakeNeighbor(world);
                } else if (scene == 2) {
                    destroy(world);
                } else if (scene == 3) {
                    kinematic(world);
                } else {
                    transfer(world);
                }
                assertEquals(Long.toUnsignedString(HASHES[scene], 16),
                        Long.toUnsignedString(B3WorldPort.getWorldStateHashForTest(world), 16),
                        "scene=" + scene + " workers=" + workers);
            } finally {
                b3DestroyWorld(world);
            }
        }
    }

    @Test
    void sleepingIslandRetainsItsNativeTimerUntilWake() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            ground(world, 5);
            b3BodyId body = box(world, b3_dynamicBody, 0, 0.5f, 0, 0.5f, 0.5f, 0.5f);
            step(world, 5);
            assertEquals(0x3daaaaab, Float.floatToRawIntBits(B3WorldPort.getBodySleepTimeForTest(body)));
            b3Body_SetAwake(body, false);
            assertEquals(0x3daaaaab, Float.floatToRawIntBits(B3WorldPort.getBodySleepTimeForTest(body)));
            b3Body_SetAwake(body, true);
            assertEquals(0, B3WorldPort.getBodySleepTimeForTest(body));
            step(world, 30);
            assertFalse(b3Body_IsAwake(body));
            assertEquals(0x3f000003, Float.floatToRawIntBits(B3WorldPort.getBodySleepTimeForTest(body)));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void publicFlagSynchronizationPreservesTheFastSimFlag() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            ground(world, 5);
            b3BodyDef body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            body.position = new b3Pos(-20, 2, 0);
            body.linearVelocity = new b3Vec3(400, 0, 0);
            b3BodyId id = b3CreateBody(world, body);
            b3CreateSphereShape(id, b3DefaultShapeDef(), new b3Sphere(b3Vec3_zero, 0.1f));
            step(world, 1);
            assertEquals(2, B3WorldPort.getBodyFlagsForTest(id)[1] & 2);
            b3Body_SetFixedRotation(id, true);
            assertEquals(2, B3WorldPort.getBodyFlagsForTest(id)[1] & 2);
            step(world, 1);
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void CompoundInertiaConsistency() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef def = b3DefaultBodyDef();
            def.type = b3_dynamicBody;
            def.rotation = b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(0.3f, -0.8f, 0.5f)), 1.3f);
            b3BodyId id = b3CreateBody(world, def);
            b3CreateHullShape(id, b3DefaultShapeDef(),
                    b3MakeOffsetBoxHull(0.5f, 0.25f, 0.5f, new b3Vec3(1, 1, 0)).base);
            b3CreateHullShape(id, b3DefaultShapeDef(),
                    b3MakeOffsetBoxHull(0.3f, 0.6f, 0.2f, new b3Vec3(-0.8f, -0.4f, 0.3f)).base);
            b3Body_ApplyMassFromShapes(id);
            b3Matrix3 local = b3Body_GetLocalRotationalInertia(id);
            assertTrue(b3AbsFloat(local.cy.x) > 0.1f);
            for (b3Quat q : new b3Quat[] { def.rotation,
                    b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(-1, 0.2f, 0.4f)), -2.1f) }) {
                b3Body_SetTransform(id, b3Body_GetPosition(id), q);
                b3Matrix3 r = b3MakeMatrixFromQuat(q);
                b3Matrix3 inertia = b3MulMM(b3MulMM(r, local), b3Transpose(r));
                b3Matrix3 product = b3MulMM(b3Body_GetWorldInverseRotationalInertia(id), inertia);
                b3Vec3[] columns = { product.cx, product.cy, product.cz };
                for (int i = 0; i < 3; ++i) {
                    assertEquals(i == 0 ? 1 : 0, columns[i].x, 1e-4f);
                    assertEquals(i == 1 ? 1 : 0, columns[i].y, 1e-4f);
                    assertEquals(i == 2 ? 1 : 0, columns[i].z, 1e-4f);
                }
            }
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void sleepWake(b3WorldId w) {
        ground(w, 5);
        b3BodyId[] stack = stack(w, 3, 0, true);
        b3BodyId plate = box(w, b3_kinematicBody, 1.04f, 2.5f, 0, 0.5f, 0.5f, 0.5f);
        b3Body_EnableSleep(plate, false);
        assertTrue(untilAsleep(w, stack[0]) < 300);
        assertFalse(b3Body_IsAwake(stack[2]));
        b3Body_SetAwake(stack[0], true);
        step(w, 5);
        assertTrue(b3Body_IsAwake(stack[2]));
        assertTrue(untilAsleep(w, stack[0]) < 300);
        box(w, b3_dynamicBody, 0, 8, 0, 0.5f, 0.5f, 0.5f);
        boolean woke = false;
        for (int i = 0; i < 180; ++i) {
            step(w, 1);
            woke |= b3Body_IsAwake(stack[0]);
        }
        assertTrue(woke);
    }

    private static void awakeNeighbor(b3WorldId w) {
        ground(w, 30);
        b3BodyId[] sleepers = stack(w, 2, -10, true);
        b3BodyId spare = box(w, b3_dynamicBody, 20, 0.5f, 0, 0.5f, 0.5f, 0.5f);
        b3Body_EnableSleep(spare, false);
        b3BodyId[] awake = stack(w, 3, 10, false);
        assertTrue(untilAsleep(w, sleepers[0]) < 300);
        assertTrue(b3Body_IsAwake(awake[0]));
        step(w, 10);
        b3Body_Disable(spare);
        step(w, 10);
        b3Body_Enable(spare);
        step(w, 10);
    }

    private static void destroy(b3WorldId w) {
        ground(w, 5);
        b3BodyId[] stack = stack(w, 4, 0, true);
        step(w, 30);
        b3DestroyBody(stack[0]);
        step(w, 30);
        b3BodyId[] statics = new b3BodyId[3];
        for (int i = 0; i < 3; ++i) {
            float x = 10 + 4 * i;
            statics[i] = box(w, b3_staticBody, x, -1, 0, 1, 1, 1);
            box(w, b3_dynamicBody, x, 0.5f, 0, 0.5f, 0.5f, 0.5f);
        }
        step(w, 30);
        b3DestroyBody(statics[0]);
        step(w, 30);
    }

    private static void kinematic(b3WorldId w) {
        ground(w, 5);
        b3BodyId body = box(w, b3_dynamicBody, 0, 0.5f, 0, 0.5f, 0.5f, 0.5f);
        b3BodyId plate = box(w, b3_kinematicBody, 0, 1.52f, 0, 1, 0.5f, 1);
        assertTrue(untilAsleep(w, body) < 300);
        b3Body_SetLinearVelocity(plate, new b3Vec3(0, -1, 0));
        step(w, 60);
        assertTrue(b3Body_IsAwake(body));
    }

    private static void transfer(b3WorldId w) {
        ground(w, 20);
        b3BodyId body = box(w, b3_dynamicBody, 0, 0.5f, 0, 0.5f, 0.5f, 0.5f);
        step(w, 30);
        b3Body_SetType(body, b3_staticBody);
        step(w, 5);
        b3Body_SetType(body, b3_dynamicBody);
        step(w, 5);
        b3Body_Disable(body);
        step(w, 5);
        b3Body_Enable(body);
        step(w, 30);
        b3BodyId a = box(w, b3_dynamicBody, -12, 0.5f, 0, 0.5f, 0.5f, 0.5f);
        b3BodyId b = box(w, b3_dynamicBody, 12, 0.5f, 0, 0.5f, 0.5f, 0.5f);
        assertTrue(untilAsleep(w, a) < 300);
        assertFalse(b3Body_IsAwake(b));
        b3SphericalJointDef joint = b3DefaultSphericalJointDef();
        joint.base.bodyIdA = a;
        joint.base.bodyIdB = b;
        b3CreateSphericalJoint(w, joint);
        step(w, 30);
    }

    private static b3BodyId[] stack(b3WorldId w, int count, float x, boolean sleep) {
        b3BodyId[] ids = new b3BodyId[count];
        for (int i = 0; i < count; ++i) {
            ids[i] = box(w, b3_dynamicBody, x, 0.5f + i, 0, 0.5f, 0.5f, 0.5f);
            b3Body_EnableSleep(ids[i], sleep);
        }
        return ids;
    }

    private static void ground(b3WorldId w, float extent) {
        box(w, b3_staticBody, 0, -1, 0, extent, 1, 5);
    }

    private static b3BodyId box(b3WorldId w, int type, float x, float y, float z, float hx, float hy,
            float hz) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = type;
        def.position = new b3Pos(x, y, z);
        b3BodyId id = b3CreateBody(w, def);
        b3CreateHullShape(id, b3DefaultShapeDef(), b3MakeBoxHull(hx, hy, hz).base);
        return id;
    }

    private static int untilAsleep(b3WorldId w, b3BodyId body) {
        for (int i = 0; i < 300; ++i) {
            step(w, 1);
            if (!b3Body_IsAwake(body)) {
                return i + 1;
            }
        }
        return 300;
    }

    private static void step(b3WorldId w, int count) {
        for (int i = 0; i < count; ++i) {
            b3World_Step(w, 1.0f / 60, 4);
        }
    }
}
