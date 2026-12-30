// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HASH_INIT;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Hash;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_BeginStep;
import static org.ngengine.box3d4j.B3.b3World_ContinueStep;
import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_GetContactEvents;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;
import static org.ngengine.box3d4j.B3.b3_taskTreeRebuild;
import static org.ngengine.box3d4j.B3.b3_taskTypeCount;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import org.junit.jupiter.api.Test;

/**
 * Host-driven step scheduling, including deferred tree work and external worker pools.
 */
final class StepSchedulingTest {
    private static final float DT = 1.0f / 60;
    private static final class Host implements AutoCloseable {
        private final boolean reverse;
        private final boolean defer;
        private final ExecutorService pool;
        private int maxBatchSize;
        private int batchCount;
        Host(boolean reverse, boolean defer, int threads) {
            this.reverse = reverse;
            this.defer = defer;
            pool = threads > 0 ? Executors.newFixedThreadPool(threads) : null;
        }

        private CompletableFuture<Void> run(b3Task task) {
            if (pool == null) {
                task.fcn.invoke(task.context);
                return CompletableFuture.completedFuture(null);
            }
            return CompletableFuture.runAsync(() -> task.fcn.invoke(task.context), pool);
        }
        void step(b3WorldId world) {
            int taskCount = 0;
            batchCount = 0;
            b3Task held = null;
            CompletableFuture<Void> pending = null;
            b3TaskBatch batch = b3World_BeginStep(world, DT, 4);
            while (batch.count > 0) {
                ++batchCount;
                taskCount += batch.count;
                maxBatchSize = Math.max(maxBatchSize, batch.count);
                List<CompletableFuture<Void>> required = new ArrayList<>();
                for (int k = 0; k < batch.count; k++) {
                    b3Task task = batch.tasks[reverse ? batch.count - 1 - k : k];
                    assertTrue(task.type >= 0 && task.type < b3_taskTypeCount);
                    if (task.deferred) {
                        assertEquals(b3_taskTreeRebuild, task.type);
                        assertNull(held);
                        held = task;
                        if (!defer) {
                            pending = run(task);
                        }
                    } else {
                        required.add(run(task));
                    }
                }
                for (CompletableFuture<Void> work : required) {
                    work.join();
                }
                assertTrue(batch.joinCount <= 1);
                for (b3Task join : batch.joinTasks) {
                    assertSame(held, join);
                    if (pending == null) {
                        pending = run(join);
                    }
                    pending.join();
                    pending = null;
                    held = null;
                }
                batch = b3World_ContinueStep(world);
            }
            assertNull(held);
            assertEquals(taskCount, b3World_GetCounters(world).taskCount);
            assertEquals(0, b3World_GetCounters(world).enqueueCount);
        }
        @Override
        public void close() {
            if (pool != null) {
                pool.shutdownNow();
            }
        }
    }

    private static b3BodyId[] hinges(b3WorldId worldId) {
        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
            b3BodyId groundId = b3CreateBody(worldId, bodyDef);

            b3BoxHull box = b3MakeBoxHull(40.0f, 1.0f, 40.0f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateHullShape(groundId, shapeDef, box.base);
        }

        int columnCount = 4;
        int rowCount = 20;
        int bodyCount = rowCount * columnCount;

        b3BodyId[] bodyIds = new b3BodyId[bodyCount];

        float h = 0.25f;
        b3BoxHull box = b3MakeBoxHull(h, h, h);

        b3ShapeDef shapeDef = b3DefaultShapeDef();

        b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
        jointDef.enableLimit = true;
        jointDef.lowerAngle = -0.1f * B3_PI;
        jointDef.upperAngle = 0.2f * B3_PI;
        jointDef.enableSpring = true;
        jointDef.hertz = 1.0f;
        jointDef.dampingRatio = 1.0f;
        jointDef.enableMotor = true;
        jointDef.maxMotorTorque = 0.25f;
        jointDef.base.localFrameA.p = new b3Vec3(-h, h, 0.0f);
        jointDef.base.localFrameB.p = new b3Vec3(-h, -h, 0.0f);
        jointDef.base.constraintHertz = 60.0f;
        jointDef.base.constraintDampingRatio = 0.0f;
        jointDef.base.drawScale = 0.5f;

        int bodyIndex = 0;
        float offset = 0.4f * h;
        float dx = 10.0f * h;
        float xBase = -0.5f * dx * (columnCount - 1.0f);

        for (int j = 0; j < columnCount; ++j) {
            float x = xBase + j * dx;

            b3BodyId prevBodyId = b3_nullBodyId;

            for (int i = 0; i < rowCount; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;

                bodyDef.position.x = x + offset * i;
                bodyDef.position.y = h + 2.0f * h * i;

                // this tests the deterministic cosine and sine functions
                float angle = (i & 1) == 0 ? -0.1f : 0.1f;
                bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle);

                b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

                if ((i & 1) == 0) {
                    prevBodyId = bodyId;
                } else {
                    jointDef.base.bodyIdA = prevBodyId;
                    jointDef.base.bodyIdB = bodyId;
                    b3CreateRevoluteJoint(worldId, jointDef);
                    prevBodyId = b3_nullBodyId;
                }

                b3CreateHullShape(bodyId, shapeDef, box.base);

                assertTrue(bodyIndex < bodyCount);
                bodyIds[bodyIndex] = bodyId;

                bodyIndex += 1;
            }
        }

        assertTrue(bodyIndex == bodyCount);

        return bodyIds;
    }

    private static void runHinges(
            int workers, boolean reverse, boolean defer, int threads, boolean alternate) {
        b3WorldDef def = b3DefaultWorldDef();
        def.workerCount = workers;
        b3WorldId world = b3CreateWorld(def);
        try (Host host = new Host(reverse, defer, threads)) {
            b3BodyId[] bodies = hinges(world);
            for (int i = 0; i < 1000; i++) {
                if (alternate && (i & 1) == 0) {
                    b3World_Step(world, DT, 4);
                } else {
                    host.step(world);
                }
                if (b3World_GetBodyEvents(world).moveCount == 0) {
                    assertEquals(0, b3World_GetAwakeBodyCount(world));
                    assertEquals(B3.b3IsDoublePrecision() ? 277 : 248, i);
                    int hash = B3_HASH_INIT;
                    ByteBuffer bytes = ByteBuffer.allocate(40).order(ByteOrder.LITTLE_ENDIAN);
                    for (b3BodyId id : bodies) {
                        b3WorldTransform t = b3Body_GetTransform(id);
                        bytes.clear();
                        if (B3.b3IsDoublePrecision()) {
                            bytes.putDouble(t.p.x).putDouble(t.p.y).putDouble(t.p.z);
                        } else {
                            bytes.putFloat((float) t.p.x).putFloat((float) t.p.y).putFloat((float) t.p.z);
                        }
                        bytes.putFloat(t.q.v.x).putFloat(t.q.v.y).putFloat(t.q.v.z).putFloat(t.q.s);
                        hash = b3Hash(hash, bytes.array(), bytes.position());
                    }
                    assertEquals(B3.b3IsDoublePrecision() ? 0x97a63bff : 0xf4cab37c, hash);
                    return;
                }
            }
            throw new AssertionError("Falling hinges did not settle");
        } finally {
            b3DestroyWorld(world);
        }
    }

    @Test
    void alternateTest() {
        runHinges(4, true, true, 0, true);
    }

    @Test
    void reverseOrderTest() {
        for (int workers : new int[] {4, 8}) {
            runHinges(workers, true, false, 0, false);
        }
    }

    @Test
    void deferredJoinTest() {
        for (int workers : new int[] {1, 4}) {
            runHinges(workers, false, true, 0, false);
            runHinges(workers, true, true, 0, false);
        }
    }

    @Test
    void pooledPullTest() {
        for (int[] pair : new int[][] {{1, 1}, {2, 2}, {4, 4}, {8, 8}, {8, 2}, {2, 8}}) {
            runHinges(pair[0], false, false, pair[1], false);
        }
    }

    @Test
    void phasedRecordingTest() {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        b3Recording rec = b3CreateRecording(0);
        try (Host host = new Host(true, true, 0)) {
            b3World_StartRecording(world, rec);
            hinges(world);
            for (int i = 0; i < 120; i++) {
                host.step(world);
            }
            b3World_StopRecording(world);
            byte[] bytes = b3Recording_GetData(rec);
            for (int workers : new int[] {1, 4}) {
                assertTrue(b3ValidateReplay(bytes, bytes.length, workers));
            }
        } finally {
            b3DestroyWorld(world);
            b3DestroyRecording(rec);
        }
    }

    private static b3BodyId createBall(b3WorldId worldId, b3Pos position) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = position;
        b3BodyId bodyId = b3CreateBody(worldId, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3Sphere sphere = new b3Sphere(new b3Vec3(0.0f, 0.0f, 0.0f), 0.5f);
        b3CreateSphereShape(bodyId, shapeDef, sphere);
        return bodyId;
    }

    private static b3WorldId createMixedScene(int workerCount) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = workerCount;
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyDef groundDef = b3DefaultBodyDef();
        b3BodyId groundId = b3CreateBody(worldId, groundDef);
        b3ShapeDef groundShapeDef = b3DefaultShapeDef();
        b3BoxHull groundBox = b3MakeBoxHull(40.0f, 1.0f, 40.0f);
        b3CreateHullShape(groundId, groundShapeDef, groundBox.base);

        b3ShapeDef sensorDef = b3DefaultShapeDef();
        sensorDef.isSensor = true;
        sensorDef.enableSensorEvents = true;
        b3BoxHull sensorBox = b3MakeOffsetBoxHull(4.0f, 2.0f, 4.0f, new b3Vec3(10.0f, 2.0f, 0.0f));
        b3CreateHullShape(groundId, sensorDef, sensorBox.base);

        b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3ShapeDef boxDef = b3DefaultShapeDef();
        boxDef.enableSensorEvents = true;
        boxDef.enableHitEvents = true;

        for (int row = 0; row < 10; ++row) {
            for (int col = 0; col < 10 - row; ++col) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(-5.0f + col * 1.05f + row * 0.525f, 0.5f + row * 1.0f, 0.0f);
                b3BodyId bodyId = b3CreateBody(worldId, bodyDef);
                b3CreateHullShape(bodyId, boxDef, box.base);
            }
        }

        b3BodyId prevId = groundId;
        for (int i = 0; i < 6; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(12.0f + i * 1.0f, 8.0f, 0.0f);
            b3BodyId linkId = b3CreateBody(worldId, bodyDef);
            b3BoxHull link = b3MakeBoxHull(0.5f, 0.125f, 0.125f);
            b3CreateHullShape(linkId, boxDef, link.base);

            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = prevId;
            jointDef.base.bodyIdB = linkId;
            jointDef.base.localFrameA.p = prevId.index1 == groundId.index1 ? new b3Vec3(11.5f, 8.0f, 0.0f)
                                                                           : new b3Vec3(0.5f, 0.0f, 0.0f);
            jointDef.base.localFrameB.p = new b3Vec3(-0.5f, 0.0f, 0.0f);
            b3CreateRevoluteJoint(worldId, jointDef);
            prevId = linkId;
        }

        for (int i = 0; i < 4; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.isBullet = true;
            bodyDef.position = new b3Pos(-30.0f, 1.0f + 2.0f * i, 0.0f);
            bodyDef.linearVelocity = new b3Vec3(200.0f, 0.0f, 0.0f);
            b3BodyId bulletId = b3CreateBody(worldId, bodyDef);
            b3ShapeDef bulletDef = b3DefaultShapeDef();
            bulletDef.enableSensorEvents = true;
            b3Sphere sphere = new b3Sphere(new b3Vec3(0.0f, 0.0f, 0.0f), 0.1f);
            b3CreateSphereShape(bulletId, bulletDef, sphere);
        }

        return worldId;
    }

    @Test
    void splitBatchTest() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = 4;
        worldDef.gravity = b3Vec3_zero;
        b3WorldId worldId = b3CreateWorld(worldDef);

        b3BodyId bodyA = createBall(worldId, new b3Pos(0.0f, 0.0f, 0.0f));
        b3BodyId bodyB = createBall(worldId, new b3Pos(2.0f, 0.0f, 0.0f));
        b3BodyId ballId = createBall(worldId, new b3Pos(0.0f, 20.0f, 0.0f));
        b3Body_SetLinearVelocity(ballId, new b3Vec3(10.0f, 0.0f, 0.0f));

        b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
        jointDef.base.bodyIdA = bodyA;
        jointDef.base.bodyIdB = bodyB;
        jointDef.base.localFrameA.p = new b3Vec3(1.0f, 0.0f, 0.0f);
        jointDef.base.localFrameB.p = new b3Vec3(-1.0f, 0.0f, 0.0f);
        b3JointId jointId = b3CreateRevoluteJoint(worldId, jointDef);

        Host host = new Host(false, true, 0);
        host.step(worldId);

        b3DestroyJoint(jointId, true);

        int stepCount = 0;
        while (b3Body_IsAwake(bodyA) && stepCount < 120) {
            host.step(worldId);
            stepCount += 1;
        }

        assertTrue(host.maxBatchSize == worldDef.workerCount + 2);
        assertTrue(b3Body_IsAwake(bodyA) == false);
        assertTrue(b3Body_IsAwake(ballId));

        b3DestroyWorld(worldId);
    }

    @Test
    void mixedSceneTest() {
        int[] workerCounts = {1, 4, 8};
        for (int w = 0; w < 3; ++w) {
            int workerCount = workerCounts[w];
            b3WorldId syncId = createMixedScene(workerCount);
            b3WorldId serialId = createMixedScene(workerCount);
            b3WorldId pooledId = createMixedScene(workerCount);

            try (Host pool = new Host(false, false, 3)) {
                Host host = new Host(true, true, 0);

                int sensorBeginTotal = 0;
                int hitTotal = 0;
                int maxBatchCount = 0;
                float timeStep = 1.0f / 60.0f;
                for (int i = 0; i < 400; ++i) {
                    b3World_Step(syncId, timeStep, 4);
                    host.step(serialId);
                    pool.step(pooledId);

                    long syncHash = B3WorldPort.getWorldStateHashForTest(syncId);
                    assertTrue(B3WorldPort.getWorldStateHashForTest(serialId) == syncHash);
                    assertTrue(B3WorldPort.getWorldStateHashForTest(pooledId) == syncHash);

                    b3SensorEvents syncSensors = b3World_GetSensorEvents(syncId);
                    b3SensorEvents serialSensors = b3World_GetSensorEvents(serialId);
                    assertTrue(syncSensors.beginCount == serialSensors.beginCount);
                    assertTrue(syncSensors.endCount == serialSensors.endCount);

                    b3ContactEvents syncContacts = b3World_GetContactEvents(syncId);
                    b3ContactEvents serialContacts = b3World_GetContactEvents(serialId);
                    assertTrue(syncContacts.beginCount == serialContacts.beginCount);
                    assertTrue(syncContacts.hitCount == serialContacts.hitCount);

                    b3BodyEvents syncBodies = b3World_GetBodyEvents(syncId);
                    b3BodyEvents serialBodies = b3World_GetBodyEvents(serialId);
                    assertTrue(syncBodies.moveCount == serialBodies.moveCount);

                    sensorBeginTotal += serialSensors.beginCount;
                    hitTotal += serialContacts.hitCount;
                    maxBatchCount = host.batchCount > maxBatchCount ? host.batchCount : maxBatchCount;
                }

                assertTrue(sensorBeginTotal > 0);
                assertTrue(hitTotal > 0);
                assertTrue(maxBatchCount == 7);
                assertTrue(b3World_GetAwakeBodyCount(serialId) < 55 + 6 + 4);

                assertTrue(b3World_GetAwakeBodyCount(syncId) == b3World_GetAwakeBodyCount(serialId));
                assertTrue(b3World_GetCounters(serialId).taskCount > 0);
            }
            b3DestroyWorld(syncId);
            b3DestroyWorld(serialId);
            b3DestroyWorld(pooledId);
        }
    }
}
