package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

final class IslandTest {
    @Test
    void persistentIslandsMergeAndSplitAfterJointRemoval() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId a = body(world, 0.0f);
            b3BodyId b = body(world, 1.0f);
            b3BodyId c = body(world, 2.0f);
            assertEquals(3, B3WorldPort.getIslandCountForTest(world));

            b3JointId ab = joint(world, a, b);
            b3JointId bc = joint(world, b, c);
            assertEquals(1, B3WorldPort.getIslandCountForTest(world));
            assertEquals(3, B3WorldPort.getBodyIslandSizeForTest(a));
            assertEquals(2, B3WorldPort.getBodyIslandJointCountForTest(c));

            b3DestroyJoint(bc, true);
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 1);
            }
            assertEquals(1, B3WorldPort.getIslandCountForTest(world));
            b3World_Step(world, 1.0f / 60.0f, 1);
            assertEquals(2, B3WorldPort.getIslandCountForTest(world));
            assertEquals(2, B3WorldPort.getBodyIslandSizeForTest(a));
            assertEquals(1, B3WorldPort.getBodyIslandSizeForTest(c));

            b3DestroyJoint(ab, true);
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 1);
            }
            assertEquals(2, B3WorldPort.getIslandCountForTest(world));
            b3World_Step(world, 1.0f / 60.0f, 1);
            assertEquals(3, B3WorldPort.getIslandCountForTest(world));
            assertEquals(1, B3WorldPort.getBodyIslandSizeForTest(a));
            assertEquals(1, B3WorldPort.getBodyIslandSizeForTest(b));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void touchingContactsParticipateInIslandConnectivity() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId a = sphereBody(world, 0.0f);
            b3BodyId b = sphereBody(world, 0.75f);
            assertEquals(2, B3WorldPort.getIslandCountForTest(world));
            B3WorldPort.stepZeroForTest(world);
            assertEquals(1, B3WorldPort.getIslandCountForTest(world));
            assertEquals(2, B3WorldPort.getBodyIslandSizeForTest(a));

            b3Body_SetTransform(b, new b3Pos(10.0f, 0.0f, 0.0f), b3Quat_identity);
            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 1);
            }
            assertEquals(1, B3WorldPort.getIslandCountForTest(world));
            b3World_Step(world, 1.0f / 60.0f, 1);
            assertEquals(2, B3WorldPort.getIslandCountForTest(world));
            assertEquals(1, B3WorldPort.getBodyIslandSizeForTest(a));
            assertEquals(1, B3WorldPort.getBodyIslandSizeForTest(b));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void solverSetsTrackAwakeSleepingStaticAndDisabledMembership() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3BodyId a = body(world, 0.0f);
            b3BodyId b = body(world, 1.0f);
            b3JointId joint = joint(world, a, b);

            assertEquals(0, B3WorldPort.getBodySolverSetForTest(ground));
            assertEquals(2, B3WorldPort.getBodySolverSetForTest(a));
            assertEquals(2, B3WorldPort.getJointSolverSetForTest(joint));
            assertEquals(1, B3WorldPort.getSolverSetBodyCountForTest(world, 0));
            assertEquals(2, B3WorldPort.getSolverSetBodyCountForTest(world, 2));
            assertEquals(1, B3WorldPort.getSolverSetIslandCountForTest(world, 2));

            b3Body_SetAwake(a, false);
            int sleepingSet = B3WorldPort.getBodySolverSetForTest(a);
            assertTrue(sleepingSet >= 3);
            assertEquals(sleepingSet, B3WorldPort.getBodySolverSetForTest(b));
            assertEquals(sleepingSet, B3WorldPort.getJointSolverSetForTest(joint));
            assertEquals(2, B3WorldPort.getSolverSetBodyCountForTest(world, sleepingSet));
            assertEquals(1, B3WorldPort.getSolverSetJointCountForTest(world, sleepingSet));
            assertEquals(1, B3WorldPort.getSolverSetIslandCountForTest(world, sleepingSet));

            b3Body_SetAwake(b, true);
            assertEquals(2, B3WorldPort.getBodySolverSetForTest(a));
            assertEquals(2, B3WorldPort.getBodySolverSetForTest(b));
            assertEquals(2, B3WorldPort.getJointSolverSetForTest(joint));

            b3Body_Disable(b);
            assertEquals(1, B3WorldPort.getBodySolverSetForTest(b));
            assertEquals(1, B3WorldPort.getJointSolverSetForTest(joint));
            assertEquals(1, B3WorldPort.getSolverSetBodyCountForTest(world, 1));
            assertEquals(1, B3WorldPort.getSolverSetJointCountForTest(world, 1));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void touchingContactMovesWithItsIslandSolverSet() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId a = sphereBody(world, 0.0f);
            b3BodyId b = sphereBody(world, 0.75f);
            B3WorldPort.stepZeroForTest(world);
            b3ContactId contact = B3WorldPort.getContactsForTest(world).get(0);
            assertEquals(2, B3WorldPort.getContactSolverSetForTest(contact));
            assertEquals(1, B3WorldPort.getSolverSetContactCountForTest(world, 2));

            b3Body_SetAwake(a, false);
            int sleepingSet = B3WorldPort.getBodySolverSetForTest(a);
            assertTrue(sleepingSet >= 3);
            assertEquals(sleepingSet, B3WorldPort.getBodySolverSetForTest(b));
            assertEquals(sleepingSet, B3WorldPort.getContactSolverSetForTest(contact));
            assertEquals(1, B3WorldPort.getSolverSetContactCountForTest(world, sleepingSet));
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void sleepingSolverSetsAllocateMergeWakeAndReuseIds() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId a = sleepingBody(world, 0.0f);
            b3BodyId b = sleepingBody(world, 1.0f);
            int setA = B3WorldPort.getBodySolverSetForTest(a);
            int setB = B3WorldPort.getBodySolverSetForTest(b);
            assertTrue(setA >= 3);
            assertTrue(setB >= 3);
            assertTrue(setA != setB);

            b3JointId joint = joint(world, a, b);
            int mergedSet = B3WorldPort.getBodySolverSetForTest(a);
            assertEquals(mergedSet, B3WorldPort.getBodySolverSetForTest(b));
            assertEquals(mergedSet, B3WorldPort.getJointSolverSetForTest(joint));
            assertEquals(2, B3WorldPort.getSolverSetBodyCountForTest(world, mergedSet));

            b3Body_SetAwake(a, true);
            assertEquals(2, B3WorldPort.getBodySolverSetForTest(a));
            assertEquals(2, B3WorldPort.getBodySolverSetForTest(b));

            b3Body_SetAwake(b, false);
            assertEquals(mergedSet, B3WorldPort.getBodySolverSetForTest(a));
            assertEquals(mergedSet, B3WorldPort.getBodySolverSetForTest(b));
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static b3BodyId body(b3WorldId world, float x) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b3_dynamicBody;
        def.position = new b3Pos(x, 0.0f, 0.0f);
        return b3CreateBody(world, def);
    }

    private static b3BodyId sphereBody(b3WorldId world, float x) {
        b3BodyId body = body(world, x);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 0.5f));
        return body;
    }

    private static b3BodyId sleepingBody(b3WorldId world, float x) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b3_dynamicBody;
        def.position = new b3Pos(x, 0.0f, 0.0f);
        def.isAwake = false;
        return b3CreateBody(world, def);
    }

    private static b3JointId joint(b3WorldId world, b3BodyId a, b3BodyId b) {
        b3DistanceJointDef def = b3DefaultDistanceJointDef();
        def.base.bodyIdA = a;
        def.base.bodyIdB = b;
        def.length = 1.0f;
        return b3CreateDistanceJoint(world, def);
    }
}
