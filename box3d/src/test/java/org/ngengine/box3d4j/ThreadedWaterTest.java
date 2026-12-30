// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.DoubleBuffer;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import org.junit.jupiter.api.Test;

/**
 * Replay concurrent per-shape forces and compare every final transform to serial application.
 */
final class ThreadedWaterTest {
    private static final int BODY_COUNT = 96;
    private static final int TASK_COUNT = 4;
    @Test
    void threadedBuoyancy() {
        double[] reference = run(null);
        ExecutorService pool = Executors.newFixedThreadPool(TASK_COUNT);
        try {
            for (int i = 0; i < 4; i++) {
                assertArrayEquals(reference, run(pool));
            }
        } finally {
            pool.shutdownNow();
        }
    }

    private static void apply(b3BodyId[] bodies, int task) {
        for (int i = task; i < BODY_COUNT; i += TASK_COUNT) {
            applyBuoyancyToBody(bodies[i]);
        }
    }

    private static double[] run(ExecutorService pool) {
        b3Recording rec = b3CreateRecording(0);

        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId worldId = b3CreateWorld(worldDef);
        try {
            b3World_StartRecording(worldId, rec);

            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.position = new b3Pos(0.0f, -4.0f, 0.0f);
            b3BodyId groundId = b3CreateBody(worldId, groundDef);
            b3BoxHull groundBox = b3MakeBoxHull(20.0f, 1.0f, 20.0f);
            b3ShapeDef groundShapeDef = b3DefaultShapeDef();
            b3CreateHullShape(groundId, groundShapeDef, groundBox.base);

            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.4f);
            b3Capsule capsule =
                    new b3Capsule(new b3Vec3(-0.4f, 0.0f, 0.0f), new b3Vec3(0.4f, 0.0f, 0.0f), 0.25f);
            b3BoxHull box = b3MakeBoxHull(0.4f, 0.3f, 0.5f);
            b3BoxHull cabin = b3MakeOffsetBoxHull(0.2f, 0.2f, 0.2f, new b3Vec3(0.0f, 0.5f, 0.0f));
            float[] densities = {0.5f, 1.0f, 1.5f, 3.0f};

            b3BodyId[] bodyIds = new b3BodyId[BODY_COUNT];
            for (int i = 0; i < BODY_COUNT; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position =
                        new b3Pos(-7.5f + 1.5f * (i % 11), 1.0f + 1.2f * (i / 11), -0.3f * (i % 5));
                bodyDef.rotation =
                        b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1.0f, 2.0f, 3.0f)), 0.37f * i);
                bodyIds[i] = b3CreateBody(worldId, bodyDef);

                b3ShapeDef shapeDef = b3DefaultShapeDef();
                shapeDef.density = densities[i % 4];

                switch (i % 3) {
                    case 0:
                        b3CreateSphereShape(bodyIds[i], shapeDef, sphere);
                        break;
                    case 1:
                        b3CreateCapsuleShape(bodyIds[i], shapeDef, capsule);
                        break;
                    default:
                        b3CreateHullShape(bodyIds[i], shapeDef, box.base);
                        break;
                }

                if (i % 7 == 0) {
                    b3CreateHullShape(bodyIds[i], shapeDef, cabin.base);
                }
            }

            for (int step = 0; step < 90; step++) {
                List<CompletableFuture<Void>> tasks = new ArrayList<>();
                for (int i = 0; i < TASK_COUNT; i++) {
                    final int task = i;
                    if (pool == null) {
                        apply(bodyIds, i);
                    } else {
                        tasks.add(CompletableFuture.runAsync(() -> apply(bodyIds, task), pool));
                    }
                }
                for (CompletableFuture<Void> task : tasks) {
                    task.join();
                }
                b3World_Step(worldId, 1.0f / 60, 4);
            }
            DoubleBuffer result = DoubleBuffer.allocate(7 * BODY_COUNT);
            for (b3BodyId id : bodyIds) {
                b3WorldTransform t = b3Body_GetTransform(id);
                result.put(t.p.x).put(t.p.y).put(t.p.z).put(t.q.v.x).put(t.q.v.y).put(t.q.v.z).put(t.q.s);
            }
            b3World_StopRecording(worldId);
            byte[] bytes = b3Recording_GetData(rec);
            assertTrue(b3ValidateReplay(bytes, bytes.length, 1));
            assertTrue(b3ValidateReplay(bytes, bytes.length, 4));
            return result.array();
        } finally {
            b3DestroyWorld(worldId);
            b3DestroyRecording(rec);
        }
    }

    private static void applyBuoyancyToBody(b3BodyId bodyId) {
        b3ShapeId[] shapeIds = new b3ShapeId[2];
        int shapeCount = b3Body_GetShapes(bodyId, shapeIds, 2);
        for (int i = 0; i < shapeCount; ++i) {
            b3Shape_ApplyBuoyancy(shapeIds[i], new b3Vec3(0.0f, 1.0f, 0.0f), new b3Pos(0.0f, 2.0f, 0.0f),
                    2.0f, new b3Vec3(0.5f, 0.0f, 0.0f), 2.0f, 2.0f, false);
        }
    }
}
