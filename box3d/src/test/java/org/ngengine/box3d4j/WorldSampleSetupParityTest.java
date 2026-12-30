package org.ngengine.box3d4j;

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
import org.ngengine.box3d4j.samples.FarMeshDrop;
import org.ngengine.box3d4j.samples.FarPyramid;
import org.ngengine.box3d4j.samples.FarRagdolls;
import org.ngengine.box3d4j.samples.FarStack;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Native setup, far-coordinate, rebuild, and contact-topology oracle for World samples.
 */
final class WorldSampleSetupParityTest {
    @Test
    void worldSamplesMatchPinnedNativeSetupsAndControls() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = FarStack.createScene()) {
            addWorld(lines, "far-stack-origin", scene);
            step(scene, 2);
            addStep(lines, "far-stack-origin-step2", scene);
            control(scene, "10km").activate();
            addWorld(lines, "far-stack-10km", scene);
            control(scene, "100km").activate();
            addWorld(lines, "far-stack-100km", scene);
            control(scene, "1000km").activate();
            addWorld(lines, "far-stack-1000km", scene);
            control(scene, "10000km").activate();
            addWorld(lines, "far-stack-10000km", scene);
            step(scene, 2);
            addStep(lines, "far-stack-10000km-step2", scene);
        }
        try (SampleScene scene = FarPyramid.createScene()) {
            addWorld(lines, "far-pyramid", scene);
            step(scene, 2);
            addStep(lines, "far-pyramid-step2", scene);
        }
        try (SampleScene scene = FarRagdolls.createScene()) {
            addWorld(lines, "far-ragdolls", scene);
            step(scene, 2);
            addStep(lines, "far-ragdolls-step2", scene);
        }
        try (SampleScene scene = FarMeshDrop.createScene()) {
            addWorld(lines, "far-mesh-drop", scene);
            step(scene, 2);
            addStep(lines, "far-mesh-drop-step2", scene);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void step(SampleScene scene, int count) {
        for (int i = 0; i < count; ++i) {
            scene.step();
        }
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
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

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_world_sample_probe");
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
        command.add(root.resolve("vendor/box3d/shared/stability.c").toString());
        command.add(root.resolve("tools/parity/box3d_world_sample_probe.c").toString());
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
