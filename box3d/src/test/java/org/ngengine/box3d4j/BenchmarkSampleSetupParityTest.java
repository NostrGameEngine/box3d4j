package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.samples.BenchmarkChains;
import org.ngengine.box3d4j.samples.BenchmarkConvexPile;
import org.ngengine.box3d4j.samples.BenchmarkDestruction;
import org.ngengine.box3d4j.samples.BenchmarkFallingTrees;
import org.ngengine.box3d4j.samples.BenchmarkJointGrid;
import org.ngengine.box3d4j.samples.BenchmarkJunkyard;
import org.ngengine.box3d4j.samples.BenchmarkLargePyramid;
import org.ngengine.box3d4j.samples.BenchmarkLargeWorld;
import org.ngengine.box3d4j.samples.BenchmarkRain;
import org.ngengine.box3d4j.samples.BenchmarkSensor;
import org.ngengine.box3d4j.samples.BenchmarkWasher;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Pinned native release-constant oracle for the Benchmark sample fixtures.
 */
final class BenchmarkSampleSetupParityTest {
    @Test
    void benchmarkTopologiesMatchThePinnedNativeReleaseConfiguration() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = BenchmarkLargePyramid.createScene()) {
            add(lines, "benchmark-large-pyramid", scene);
        }
        try (SampleScene scene = BenchmarkJointGrid.createScene()) {
            add(lines, "benchmark-joint-grid", scene);
        }
        try (SampleScene scene = BenchmarkRain.createScene()) {
            add(lines, "benchmark-rain-initial", scene);
            scene.step();
            add(lines, "benchmark-rain-step1", scene);
        }
        try (SampleScene scene = BenchmarkFallingTrees.createScene()) {
            add(lines, "benchmark-falling-trees", scene);
        }
        try (SampleScene scene = BenchmarkWasher.createScene()) {
            add(lines, "benchmark-washer", scene);
        }
        try (SampleScene scene = BenchmarkSensor.createScene()) {
            add(lines, "benchmark-sensor", scene);
        }
        try (SampleScene scene = BenchmarkChains.createScene()) {
            add(lines, "benchmark-chains", scene);
        }
        try (SampleScene scene = BenchmarkDestruction.createScene()) {
            add(lines, "benchmark-destruction", scene);
        }
        try (SampleScene scene = BenchmarkJunkyard.createScene()) {
            add(lines, "benchmark-junkyard", scene);
        }
        try (SampleScene scene = BenchmarkConvexPile.createScene()) {
            add(lines, "benchmark-convex-pile", scene);
        }
        lines.add("benchmark-large-world "
                + BenchmarkLargeWorld.GRID_COUNT * BenchmarkLargeWorld.GRID_COUNT + " "
                + BenchmarkLargeWorld.GRID_COUNT * BenchmarkLargeWorld.GRID_COUNT + " 0");
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void add(List<String> lines, String name, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        lines.add(name + " " + counters.bodyCount + " " + counters.shapeCount
                + " " + counters.jointCount);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_benchmark_sample_probe");
        Files.createDirectories(output);
        List<String> command = List.of("clang", "-std=c17", "-O2",
                "-I" + root.resolve("vendor/box3d/include"),
                "-I" + root.resolve("vendor/box3d/shared"),
                root.resolve("tools/parity/box3d_benchmark_sample_probe.c").toString(),
                "-o", executable.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(compile.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), text);
        Process run = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        text = new String(run.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), text);
        return text;
    }
}
