package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetAwakeBodyCount;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3World_GetBounds;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.samples.FallingRagdolls;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Pinned native Box3D determinism oracle for the complete Falling Ragdolls run.
 */
final class DeterminismSampleSetupParityTest {
    private static final int EXPECTED_STEP_COUNT = 307;
    private static final int EXPECTED_SLEEP_STEP = 306;
    private static final int EXPECTED_HASH = 0xacfd7f3b;

    @Test
    void fallingRagdollsMatchesPinnedNativeRun() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = FallingRagdolls.createScene()) {
            addWorld(lines, "falling-ragdolls", scene);
            scene.step();
            addTrace(lines, 1, scene);
            scene.step();
            addTrace(lines, 2, scene);
            addStep(lines, "falling-ragdolls-step2", scene);
            for (int step = 3; step <= EXPECTED_STEP_COUNT; ++step) {
                scene.step();
                addLongTrace(lines, step, scene);
            }
        }

        FallingRagdolls.Result result = FallingRagdolls.runUntilSleep(1, 2400);
        List<String> nativeLines = List.of(runProbe().split("\\R"));
        assertEquals(nativeLines.subList(0, lines.size()), lines);
        assertEquals("result 1 307 306 acfd7f3b 0", nativeLines.get(lines.size()),
                "pinned upstream sleep step and transform hash changed");
        assertEquals("true 307 306 acfd7f3b 0", String.format(Locale.ROOT,
                "%s %d %d %08x %d", result.done, result.stepCount, result.sleepStep,
                result.hash, result.sample.awakeBodyCount));
    }

    /**
     * Direct translation of test_determinism.c / MultithreadingTest.
     */
    @Test
    void fallingRagdollsIsDeterministicAcrossUpstreamWorkerCounts() {
        for (int workerCount = 1; workerCount < 6; ++workerCount) {
            FallingRagdolls.Result result = FallingRagdolls.runUntilSleep(workerCount, 500);
            String context = "workerCount=" + workerCount;
            assertEquals(true, result.done, context);
            assertEquals(EXPECTED_STEP_COUNT, result.stepCount, context);
            assertEquals(EXPECTED_SLEEP_STEP, result.sleepStep, context);
            assertEquals(EXPECTED_HASH, result.hash, context);
            assertEquals(0, result.sample.awakeBodyCount, context);
        }
    }

    private static void addWorld(List<String> lines, String name, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        b3AABB bounds = b3World_GetBounds(scene.worldId());
        lines.add(String.format(Locale.ROOT,
                "world %s %016x %d %d %d %d %08x %08x %08x %08x %08x %08x",
                name, B3WorldPort.getWorldStateHashForTest(scene.worldId()),
                counters.bodyCount, counters.shapeCount, counters.contactCount,
                counters.jointCount, bits(bounds.lowerBound.x), bits(bounds.lowerBound.y),
                bits(bounds.lowerBound.z), bits(bounds.upperBound.x),
                bits(bounds.upperBound.y), bits(bounds.upperBound.z)));
    }

    private static void addStep(List<String> lines, String name, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        lines.add(String.format(Locale.ROOT, "step %s %d %d %d %d", name,
                counters.bodyCount, counters.shapeCount, counters.contactCount,
                counters.jointCount));
    }

    private static void addTrace(List<String> lines, int step, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        b3BodyEvents events = b3World_GetBodyEvents(scene.worldId());
        StringBuilder line = new StringBuilder(String.format(Locale.ROOT,
                "trace %d %016x %d %d %d", step,
                B3WorldPort.getWorldStateHashForTest(scene.worldId()), counters.contactCount,
                b3World_GetAwakeBodyCount(scene.worldId()), events.moveCount));
        for (int count : counters.colorCounts) {
            line.append(' ').append(count);
        }
        lines.add(line.toString());
    }

    private static void addLongTrace(List<String> lines, int step, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        b3BodyEvents events = b3World_GetBodyEvents(scene.worldId());
        lines.add(String.format(Locale.ROOT, "long-trace %d %016x %d %d %d", step,
                B3WorldPort.getWorldStateHashForTest(scene.worldId()), counters.contactCount,
                b3World_GetAwakeBodyCount(scene.worldId()), events.moveCount));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_determinism_sample_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>();
        command.add("clang");
        command.add("-std=c17");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        command.add("-I" + root.resolve("vendor/box3d/shared"));
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted(Comparator.naturalOrder()).map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("vendor/box3d/shared/utils.c").toString());
        command.add(root.resolve("vendor/box3d/shared/human.c").toString());
        command.add(root.resolve("vendor/box3d/shared/determinism.c").toString());
        command.add(root.resolve("tools/parity/box3d_determinism_sample_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), text);
        Process run = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        text = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), text);
        return text;
    }
}
