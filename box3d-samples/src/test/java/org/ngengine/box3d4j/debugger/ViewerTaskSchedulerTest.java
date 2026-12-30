package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetWorkerCount;
import static org.ngengine.box3d4j.B3.b3World_SetWorkerCount;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.jme3.asset.DesktopAssetManager;
import com.jme3.scene.Node;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.ngengine.box3d4j.samples.RayCurtain;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

final class ViewerTaskSchedulerTest {
    @Test
    void schedulerRunsTasksOnTheViewerWorkerPool() throws Exception {
        Set<String> threads = ConcurrentHashMap.newKeySet();
        CountDownLatch started = new CountDownLatch(3);
        CountDownLatch release = new CountDownLatch(1);
        List<Object> handles = new ArrayList<>();
        try (ViewerTaskScheduler scheduler = new ViewerTaskScheduler(4)) {
            for (int i = 0; i < 3; ++i) {
                handles.add(scheduler.enqueue((Object context) -> {
                    threads.add(Thread.currentThread().getName());
                    started.countDown();
                    try {
                        if (!release.await(5, TimeUnit.SECONDS)) {
                            throw new IllegalStateException("timed out waiting for test release");
                        }
                    } catch (InterruptedException exception) {
                        Thread.currentThread().interrupt();
                        throw new IllegalStateException(exception);
                    }
                }, null, "viewer test"));
            }
            assertTrue(started.await(5, TimeUnit.SECONDS));
            release.countDown();
            for (Object handle : handles) {
                scheduler.finish(handle);
            }
        }
        assertEquals(3, threads.size());
        assertTrue(threads.stream().allMatch((String name) -> name.startsWith("box3d4j_viewer_")));
    }

    @Test
    void finishPropagatesTaskFailures() {
        try (ViewerTaskScheduler scheduler = new ViewerTaskScheduler(2)) {
            Object handle = scheduler.enqueue((Object context) -> {
                throw new IllegalArgumentException("physics failure");
            }, null, "failing task");
            IllegalArgumentException failure = assertThrows(IllegalArgumentException.class,
                    () -> scheduler.finish(handle));
            assertEquals("physics failure", failure.getMessage());
        }
    }

    @Test
    void oneWorkerRunsSeriallyOnTheSteppingThread() {
        String steppingThread = Thread.currentThread().getName();
        String[] taskThread = new String[1];
        try (ViewerTaskScheduler scheduler = new ViewerTaskScheduler(1)) {
            Object handle = scheduler.enqueue(
                    (Object context) -> taskThread[0] = Thread.currentThread().getName(),
                    null, "serial task");
            scheduler.finish(handle);
        }
        assertEquals(steppingThread, taskThread[0]);
    }

    @Test
    void rendererHooksInstallTheViewerSchedulerOnLiveWorlds() {
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), new Node("root"));
        try (ViewerTaskScheduler scheduler = new ViewerTaskScheduler(4);
                SampleScene scene = RayCurtain.createScene(renderer.hooks(scheduler))) {
            assertEquals(4, b3World_GetWorkerCount(scene.worldId()));
            scene.step();
            assertTrue(b3World_GetCounters(scene.worldId()).taskCount > 0);
        }
    }

    @Test
    void liveWorldAndViewerPoolResizeInPlaceAcrossStepBoundaries() {
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), new Node("root"));
        try (ViewerTaskScheduler scheduler = new ViewerTaskScheduler(1);
                SampleScene scene = RayCurtain.createScene(renderer.hooks(scheduler))) {
            int originalBodyCount = b3World_GetCounters(scene.worldId()).bodyCount;
            for (int workers : new int[] { 2, 4, 8, 3, 1, 6, 1 }) {
                scheduler.resize(workers);
                b3World_SetWorkerCount(scene.worldId(), workers);
                scene.step();
                assertEquals(workers, scheduler.workerCount());
                assertEquals(workers, b3World_GetWorkerCount(scene.worldId()));
                assertEquals(originalBodyCount, b3World_GetCounters(scene.worldId()).bodyCount);
            }
        }
    }

    @Test
    void defaultWorkerCountMatchesTheUpstreamViewerPolicy() {
        String previous = System.getProperty("box3d4j.debugger.workers");
        try {
            System.clearProperty("box3d4j.debugger.workers");
            assertEquals(1, Box3D4JDebugger.configuredWorkerCount(1));
            assertEquals(4, Box3D4JDebugger.configuredWorkerCount(8));
            assertEquals(8, Box3D4JDebugger.configuredWorkerCount(64));
            System.setProperty("box3d4j.debugger.workers", "3");
            assertEquals(3, Box3D4JDebugger.configuredWorkerCount(64));
        } finally {
            if (previous == null) {
                System.clearProperty("box3d4j.debugger.workers");
            } else {
                System.setProperty("box3d4j.debugger.workers", previous);
            }
        }
    }

    @Test
    void physicsCatchUpIsBoundedForInteractiveRendering() {
        assertEquals(1, Box3D4JDebugger.maxPhysicsStepsPerFrame(60.0f));
        assertEquals(2, Box3D4JDebugger.maxPhysicsStepsPerFrame(120.0f));
        assertEquals(4, Box3D4JDebugger.maxPhysicsStepsPerFrame(240.0f));
    }
}
