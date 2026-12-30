package org.ngengine.box3d4j.debugger;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;

final class ViewerPhysicsLoopTest {
    @Test
    void pollNeverWaitsForAnInFlightPhysicsBatch() throws Exception {
        CountDownLatch entered = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        try (ViewerPhysicsLoop loop = new ViewerPhysicsLoop()) {
            loop.submit(() -> {
                entered.countDown();
                release.await();
                return new ViewerPhysicsLoop.BatchResult(1, 1, false, false, false);
            });
            assertTrue(entered.await(2, TimeUnit.SECONDS));
            long start = System.nanoTime();
            assertNull(loop.poll());
            assertTrue(System.nanoTime() - start < TimeUnit.MILLISECONDS.toNanos(250),
                    "the jME thread must not join an unfinished physics tick");
            release.countDown();
            ViewerPhysicsLoop.BatchResult result;
            do {
                result = loop.poll();
                if (result == null) {
                    Thread.yield();
                }
            } while (result == null);
            assertEquals(1, result.advancedSteps);
        }
    }

    @Test
    void batchesRunOnTheDedicatedPhysicsThread() {
        AtomicReference<String> threadName = new AtomicReference<>();
        try (ViewerPhysicsLoop loop = new ViewerPhysicsLoop()) {
            loop.submit(() -> {
                threadName.set(Thread.currentThread().getName());
                return new ViewerPhysicsLoop.BatchResult(0, 0, false, false, true);
            });
            ViewerPhysicsLoop.BatchResult result = loop.awaitIdle();
            assertNotNull(result);
            assertTrue(result.hadCommands);
            assertEquals("box3d4j_viewer_physics", threadName.get());
            assertNotEquals(Thread.currentThread().getName(), threadName.get());
        }
    }
}
