package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

final class StagedStepTest {
    @Test
    void incompleteOrDuplicateWorkCannotAdvanceOrDestroyTheWorld() {
        b3WorldId world = B3.b3CreateWorld(B3.b3DefaultWorldDef());
        try {
            b3BodyDef def = B3.b3DefaultBodyDef();
            def.type = B3.b3_dynamicBody;
            b3BodyId body = B3.b3CreateBody(world, def);
            B3.b3CreateSphereShape(body, B3.b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            b3TaskBatch batch = B3.b3World_BeginStep(world, 0.125f, 1);
            assertTrue(batch.count > 0);
            assertThrows(IllegalStateException.class, () -> B3.b3World_ContinueStep(world));
            assertThrows(IllegalStateException.class, () -> B3.b3World_Step(world, 0, 1));
            assertThrows(IllegalStateException.class, () -> B3.b3World_BeginStep(world, 0, 1));
            assertThrows(IllegalStateException.class, () -> B3.b3DestroyWorld(world));
            assertThrows(IllegalStateException.class, () -> B3.b3Body_SetAwake(body, false));
            while (batch.count != 0) {
                for (b3Task task : batch.tasks) {
                    assertThrows(IllegalStateException.class, () -> task.fcn.invoke(new Object()));
                    task.fcn.invoke(task.context);
                    assertThrows(IllegalStateException.class, () -> task.fcn.invoke(task.context));
                }
                batch = B3.b3World_ContinueStep(world);
            }
            assertThrows(IllegalStateException.class, () -> B3.b3World_ContinueStep(world));
            assertEquals(-1.25f, B3.b3Body_GetLinearVelocity(body).y);
        } finally {
            B3.b3DestroyWorld(world);
        }
    }

    @Test
    void typedPushCanJoinWithoutFinishOnASingleWorker() {
        ExecutorService executor = Executors.newSingleThreadExecutor();
        AtomicInteger solves = new AtomicInteger();
        b3WorldDef def = B3.b3DefaultWorldDef();
        def.workerCount = 4;
        def.enqueueTypedTask = (b3TaskCallback task, Object context, Object user, int type) -> {
            if (type == B3.b3_taskSolver) {
                solves.incrementAndGet();
            }
            return executor.submit(() -> task.invoke(context));
        };
        b3WorldId world = B3.b3CreateWorld(def);
        try {
            b3BodyDef bd = B3.b3DefaultBodyDef();
            bd.type = B3.b3_dynamicBody;
            b3BodyId body = B3.b3CreateBody(world, bd);
            B3.b3CreateSphereShape(body, B3.b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), 1));
            for (int i = 0; i < 10; ++i) {
                B3.b3World_Step(world, 0.125f, 4);
            }
            assertEquals(30, solves.get());
            assertEquals(-12.5f, B3.b3Body_GetLinearVelocity(body).y);
        } finally {
            B3.b3DestroyWorld(world);
            executor.shutdownNow();
        }
    }
}
