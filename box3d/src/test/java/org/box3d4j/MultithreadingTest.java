package org.box3d4j;

import static org.box3d4j.B3.B3_MAX_WORKERS;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyJoint;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3World_GetCounters;
import static org.box3d4j.B3.b3World_GetWorkerCount;
import static org.box3d4j.B3.b3World_SetWorkerCount;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

final class MultithreadingTest {
    @Test
    void adapterRejectsInvalidWorkerCounts() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        assertThrows(NullPointerException.class, () -> worldDef.setTaskScheduler(null));
        assertThrows(IllegalArgumentException.class,
                () -> worldDef.setTaskScheduler(new InvalidScheduler(0)));
        assertThrows(IllegalArgumentException.class,
                () -> worldDef.setTaskScheduler(new InvalidScheduler(B3_MAX_WORKERS + 1)));
    }

    @Test
    void builtInSchedulerReusesFixedSlotsAndPropagatesTaskFailures() {
        AtomicInteger calls = new AtomicInteger();
        try (B3BuiltInTaskScheduler scheduler = new B3BuiltInTaskScheduler(4)) {
            for (int round = 0; round < 300; ++round) {
                Object[] handles = new Object[4];
                for (int i = 0; i < handles.length; ++i) {
                    handles[i] = scheduler.enqueue((Object context) -> calls.incrementAndGet(), null,
                            "reuse");
                }
                for (Object handle : handles) {
                    scheduler.finish(handle);
                }
                scheduler.reset();
            }
            assertEquals(1200, calls.get());

            Object failed = scheduler.enqueue((Object context) -> {
                throw new IllegalStateException("expected scheduler failure");
            }, null, "failure");
            IllegalStateException exception = assertThrows(IllegalStateException.class,
                    () -> scheduler.finish(failed));
            assertEquals("expected scheduler failure", exception.getMessage());
            scheduler.reset();
        }
    }

    @Test
    void customSchedulerRunsAndJoinsNativeShapedTasks() throws Exception {
        ExecutorService executor = Executors.newFixedThreadPool(3);
        TrackingScheduler scheduler = new TrackingScheduler(executor, 3);
        try {
            long serial = simulate(1, null, 1);
            long scheduled = simulate(3, scheduler, 1);
            assertEquals(serial, scheduled);
            assertEquals(76, scheduler.enqueueCount.get());
            assertEquals(76, scheduler.finishCount.get());
            assertEquals(Set.of("self pairs", "rebuild tree", "solve[0]", "solve[1]", "solve[2]", "ccd"),
                    scheduler.taskNames);
            assertTrue(scheduler.threadNames.size() > 1, scheduler.threadNames.toString());
        } finally {
            executor.shutdownNow();
            assertTrue(executor.awaitTermination(10, TimeUnit.SECONDS));
        }
    }

    @Test
    void adaptiveWorkersRespectBlockThresholdsAndTheConfiguredLimit() {
        assertEquals(1, B3WorldPort.computeSolverWorkerCount(0, 0, 0, 8));
        assertEquals(1, B3WorldPort.computeSolverWorkerCount(1, 1, 1, 8));
        assertEquals(2, B3WorldPort.computeSolverWorkerCount(1, 2, 1, 8));
        assertEquals(2, B3WorldPort.computeSolverWorkerCount(4, 4, 1, 8));
        assertEquals(3, B3WorldPort.computeSolverWorkerCount(4, 5, 1, 8));
        assertEquals(4, B3WorldPort.computeSolverWorkerCount(32, 0, 0, 4));
    }

    @Test
    void adaptiveWorkersLimitOnlySolverCallbacksAndPreserveState() throws Exception {
        ExecutorService executor = Executors.newFixedThreadPool(4);
        try {
            TrackingScheduler scheduler = new TrackingScheduler(executor, 4);
            b3WorldDef def = b3DefaultWorldDef();
            def.enableAdaptiveSolverWorkers = true;
            def.enableSleep = false;
            def.setTaskScheduler(scheduler);
            b3WorldId world = b3CreateWorld(def);
            try {
                populate(world);
                for (int i = 0; i < 10; ++i) {
                    b3World_Step(world, 1.0f / 60.0f, 2);
                }
                assertEquals(4, b3World_GetWorkerCount(world));
                assertEquals(Set.of("self pairs", "rebuild tree", "solve[0]", "solve[1]", "solve[2]", "ccd"),
                        scheduler.taskNames);
                assertEquals(scheduler.enqueueCount.get(), scheduler.finishCount.get());
                assertEquals(simulate(1, null, 2), B3WorldPort.getWorldStateHashForTest(world));
            } finally {
                b3DestroyWorld(world);
            }
        } finally {
            executor.shutdown();
            assertTrue(executor.awaitTermination(10, TimeUnit.SECONDS));
        }
    }

    @Test
    void adaptiveWorkersPreserveColoredContactResults() {
        long serial = simulateColoredContacts(1);
        assertEquals(serial, simulateColoredContacts(4, true));
        assertEquals(serial, simulateColoredContacts(8, true));
    }

    @Test
    void builtInSchedulerIsBitwiseDeterministicAcrossWorkerCounts() {
        long serial = simulate(1, null, 2);
        assertEquals(serial, simulate(2, null, 2));
        assertEquals(serial, simulate(4, null, 2));
        assertEquals(serial, simulate(8, null, 2));
    }

    @Test
    void denseSubstepSchedulerIsBitwiseDeterministicAcrossWorkerCounts() {
        long serial = simulate(1, null, 32);
        assertEquals(serial, simulate(2, null, 32));
        assertEquals(serial, simulate(4, null, 32));
        assertEquals(serial, simulate(8, null, 32));
    }

    @Test
    void bulletStageIsBitwiseDeterministicAndUsesItsNativeTaskName() throws Exception {
        long serial = simulateBullets(1, null);
        assertEquals(serial, simulateBullets(2, null));
        assertEquals(serial, simulateBullets(4, null));
        assertEquals(serial, simulateBullets(8, null));

        ExecutorService executor = Executors.newFixedThreadPool(3);
        TrackingScheduler scheduler = new TrackingScheduler(executor, 3);
        try {
            assertEquals(serial, simulateBullets(3, scheduler));
            assertTrue(scheduler.taskNames.contains("ccd"), scheduler.taskNames.toString());
            assertTrue(scheduler.taskNames.contains("bullets"), scheduler.taskNames.toString());
            assertEquals(scheduler.enqueueCount.get(), scheduler.finishCount.get());
        } finally {
            executor.shutdownNow();
            assertTrue(executor.awaitTermination(10, TimeUnit.SECONDS));
        }
    }

    @Test
    void deferredIslandSplitRunsAsAJoinedNativeTask() throws Exception {
        ExecutorService executor = Executors.newFixedThreadPool(3);
        TrackingScheduler scheduler = new TrackingScheduler(executor, 3);
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        worldDef.setTaskScheduler(scheduler);
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyId[] bodies = new b3BodyId[3];
            for (int i = 0; i < bodies.length; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.type = b3_dynamicBody;
                bodyDef.position = new b3Pos(i, 0.0f, 0.0f);
                bodies[i] = b3CreateBody(world, bodyDef);
            }
            b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
            jointDef.length = 1.0f;
            jointDef.base.bodyIdA = bodies[0];
            jointDef.base.bodyIdB = bodies[1];
            b3CreateDistanceJoint(world, jointDef);
            jointDef.base.bodyIdA = bodies[1];
            jointDef.base.bodyIdB = bodies[2];
            b3JointId removed = b3CreateDistanceJoint(world, jointDef);
            b3DestroyJoint(removed, true);

            for (int i = 0; i < 30; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 1);
            }
            assertEquals(1, B3WorldPort.getIslandCountForTest(world));
            scheduler.enqueueCount.set(0);
            scheduler.finishCount.set(0);
            scheduler.taskNames.clear();

            b3World_Step(world, 1.0f / 60.0f, 1);
            assertEquals(2, B3WorldPort.getIslandCountForTest(world));
            assertEquals(5, scheduler.enqueueCount.get());
            assertEquals(5, scheduler.finishCount.get());
            assertEquals(Set.of("split", "solve[0]", "solve[1]", "solve[2]", "ccd"),
                    scheduler.taskNames);
        } finally {
            b3DestroyWorld(world);
            executor.shutdownNow();
            assertTrue(executor.awaitTermination(10, TimeUnit.SECONDS));
        }
    }

    @Test
    void builtInSchedulerMatchesPinnedNativeAcrossWorkerCounts() throws Exception {
        StringBuilder actual = new StringBuilder();
        for (int workerCount : new int[] { 1, 2, 3, 4, 8 }) {
            if (actual.length() > 0) {
                actual.append('\n');
            }
            actual.append(String.format("pair tasks workers %d %d", workerCount,
                    pairTaskCount(workerCount)));
        }
        for (int workerCount : new int[] { 1, 2, 3, 4, 8 }) {
            if (actual.length() > 0) {
                actual.append('\n');
            }
            actual.append(String.format("sensor tasks workers %d %d", workerCount,
                    sensorTaskCount(workerCount)));
        }
        for (int workerCount : new int[] { 1, 2, 3, 4, 8 }) {
            if (actual.length() > 0) {
                actual.append('\n');
            }
            actual.append(String.format("collide tasks workers %d %d", workerCount,
                    collideTaskCount(workerCount)));
        }
        for (int workerCount : new int[] { 1, 2, 3, 4, 8 }) {
            if (actual.length() > 0) {
                actual.append('\n');
            }
            actual.append(String.format("workers %d %016x", workerCount,
                    simulate(workerCount, null, 2)));
        }
        for (int workerCount : new int[] { 1, 2, 3, 4, 8 }) {
            if (actual.length() > 0) {
                actual.append('\n');
            }
            actual.append(String.format("colored contacts workers %d %016x", workerCount,
                    simulateColoredContacts(workerCount)));
        }
        assertEquals(runNativeProbe(), actual.toString());
    }

    /**
     * Direct API sequence from upstream WorldTest / TestSetWorkerCount.
     */
    @Test
    void workerCountCanRebuildClampAndReuseTheOwnedScheduler() {
        b3WorldDef worldDef = b3DefaultWorldDef();
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            populate(world);
            assertEquals(1, b3World_GetWorkerCount(world));
            b3World_SetWorkerCount(world, 4);
            assertEquals(4, b3World_GetWorkerCount(world));
            b3World_Step(world, 1.0f / 60.0f, 1);
            assertEquals(12, b3World_GetCounters(world).taskCount);

            b3World_SetWorkerCount(world, 4);
            assertEquals(4, b3World_GetWorkerCount(world));
            b3World_Step(world, 1.0f / 60.0f, 1);

            b3World_SetWorkerCount(world, 0);
            assertEquals(1, b3World_GetWorkerCount(world));
            b3World_Step(world, 1.0f / 60.0f, 1);
            assertEquals(2, b3World_GetCounters(world).taskCount);

            b3World_SetWorkerCount(world, -5);
            assertEquals(1, b3World_GetWorkerCount(world));
            b3World_Step(world, 1.0f / 60.0f, 1);

            b3World_SetWorkerCount(world, B3_MAX_WORKERS + 10);
            assertEquals(B3_MAX_WORKERS, b3World_GetWorkerCount(world));
            b3World_Step(world, 1.0f / 60.0f, 1);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static int pairTaskCount(int workerCount) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = workerCount;
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            populate(world);
            b3World_Step(world, 0.0f, 1);
            return b3World_GetCounters(world).taskCount;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static int sensorTaskCount(int workerCount) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = workerCount;
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.isSensor = true;
            shapeDef.enableSensorEvents = true;
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.25f);
            for (int i = 0; i < 33; ++i) {
                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.position = new b3Pos(10.0f * i, 0.0f, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateSphereShape(body, shapeDef, sphere);
            }
            b3World_Step(world, 0.0f, 1);
            b3World_Step(world, 0.0f, 1);
            return b3World_GetCounters(world).taskCount;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static int collideTaskCount(int workerCount) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = workerCount;
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            for (int i = 0; i < 41; ++i) {
                b3BodyDef staticDef = b3DefaultBodyDef();
                staticDef.position = new b3Pos(10.0f * i, 0.0f, 0.0f);
                b3BodyId staticBody = b3CreateBody(world, staticDef);
                b3CreateSphereShape(staticBody, shapeDef, sphere);

                b3BodyDef dynamicDef = b3DefaultBodyDef();
                dynamicDef.type = b3_dynamicBody;
                dynamicDef.position = staticDef.position.copy();
                b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
                b3CreateSphereShape(dynamicBody, shapeDef, sphere);
            }
            b3World_Step(world, 0.0f, 1);
            b3World_Step(world, 0.0f, 1);
            return b3World_GetCounters(world).taskCount;
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static long simulate(int workerCount, B3TaskScheduler scheduler, int subSteps) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.enableSleep = false;
        if (scheduler != null) {
            worldDef.setTaskScheduler(scheduler);
        } else {
            worldDef.workerCount = workerCount;
        }
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            populate(world);
            for (int i = 0; i < 10; ++i) {
                b3World_Step(world, 1.0f / 60.0f, subSteps);
            }
            assertTrue(b3World_GetCounters(world).taskCount > 0);
            return B3WorldPort.getWorldStateHashForTest(world);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static long simulateBullets(int workerCount, B3TaskScheduler scheduler) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.gravity = new b3Vec3();
        worldDef.enableSleep = false;
        if (scheduler != null) {
            worldDef.setTaskScheduler(scheduler);
        } else {
            worldDef.workerCount = workerCount;
        }
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            for (int i = 0; i < 17; ++i) {
                float targetX = 10.0f * i;
                b3BodyDef targetDef = b3DefaultBodyDef();
                targetDef.type = b3_dynamicBody;
                targetDef.position = new b3Pos(targetX, 0.0f, 0.0f);
                b3BodyId target = b3CreateBody(world, targetDef);
                b3CreateSphereShape(target, shapeDef,
                        new b3Sphere(new b3Vec3(), 0.5f));

                b3BodyDef bulletDef = b3DefaultBodyDef();
                bulletDef.type = b3_dynamicBody;
                bulletDef.position = new b3Pos(targetX - 2.0f, 0.0f, 0.0f);
                bulletDef.linearVelocity = new b3Vec3(240.0f, 0.0f, 0.0f);
                bulletDef.isBullet = true;
                b3BodyId bullet = b3CreateBody(world, bulletDef);
                b3CreateSphereShape(bullet, shapeDef,
                        new b3Sphere(new b3Vec3(), 0.2f));
            }
            b3World_Step(world, 1.0f / 60.0f, 4);
            return B3WorldPort.getWorldStateHashForTest(world);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static long simulateColoredContacts(int workerCount) {
        return simulateColoredContacts(workerCount, false);
    }

    private static long simulateColoredContacts(int workerCount, boolean adaptive) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.enableAdaptiveSolverWorkers = adaptive;
        worldDef.gravity = new b3Vec3();
        worldDef.enableSleep = false;
        worldDef.workerCount = workerCount;
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 1.0f);
            for (int i = 0; i < 65; ++i) {
                b3BodyDef staticDef = b3DefaultBodyDef();
                staticDef.position = new b3Pos(4.0f * i, 0.0f, 0.0f);
                b3BodyId staticBody = b3CreateBody(world, staticDef);
                b3CreateSphereShape(staticBody, shapeDef, sphere);

                b3BodyDef dynamicDef = b3DefaultBodyDef();
                dynamicDef.type = b3_dynamicBody;
                dynamicDef.position = new b3Pos(4.0f * i + 1.5f, 0.0f, 0.0f);
                b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
                b3CreateSphereShape(dynamicBody, shapeDef, sphere);
            }
            for (int i = 0; i < 5; ++i) {
                b3World_Step(world, 1.0f / 60.0f, 2);
            }
            return B3WorldPort.getWorldStateHashForTest(world);
        } finally {
            b3DestroyWorld(world);
        }
    }

    private static void populate(b3WorldId world) {
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.25f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        for (int i = 0; i < 193; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(4.0f * (i % 20), 10.0f + 4.0f * (i / 20), 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, shapeDef, sphere);
        }
    }

    private static String runNativeProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_multithreading_probe");
        Files.createDirectories(output);
        java.util.List<String> command = new java.util.ArrayList<>(Arrays.asList(
                "clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_multithreading_probe.c").toString());
        command.addAll(Arrays.asList("-pthread", "-lm", "-o", executable.toString()));
        Process process = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);
        process = new ProcessBuilder(executable.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return text;
    }

    private static final class InvalidScheduler implements B3TaskScheduler {
        private final int workerCount;

        InvalidScheduler(int workerCount) {
            this.workerCount = workerCount;
        }

        @Override
        public int workerCount() {
            return workerCount;
        }

        @Override
        public Object enqueue(b3TaskCallback task, Object context, String name) {
            return null;
        }

        @Override
        public void finish(Object handle) {
        }
    }

    private static final class TrackingScheduler implements B3TaskScheduler {
        final ExecutorService executor;
        final int workerCount;
        final AtomicInteger enqueueCount = new AtomicInteger();
        final AtomicInteger finishCount = new AtomicInteger();
        final Set<String> taskNames = ConcurrentHashMap.newKeySet();
        final Set<String> threadNames = ConcurrentHashMap.newKeySet();

        TrackingScheduler(ExecutorService executor, int workerCount) {
            this.executor = executor;
            this.workerCount = workerCount;
        }

        @Override
        public int workerCount() {
            return workerCount;
        }

        @Override
        public Object enqueue(b3TaskCallback task, Object taskContext, String taskName) {
            enqueueCount.incrementAndGet();
            taskNames.add(taskName);
            return executor.submit(() -> {
                threadNames.add(Thread.currentThread().getName());
                task.invoke(taskContext);
            });
        }

        @Override
        public void finish(Object taskHandle) {
            finishCount.incrementAndGet();
            try {
                ((Future<?>) taskHandle).get();
            } catch (InterruptedException exception) {
                Thread.currentThread().interrupt();
                throw new IllegalStateException(exception);
            } catch (ExecutionException exception) {
                throw new IllegalStateException(exception.getCause());
            }
        }
    }
}
