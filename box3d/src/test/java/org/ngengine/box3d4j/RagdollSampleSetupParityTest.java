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
import org.ngengine.box3d4j.samples.RagdollBox;
import org.ngengine.box3d4j.samples.RagdollIncline;
import org.ngengine.box3d4j.samples.RagdollMesh;
import org.ngengine.box3d4j.samples.RagdollPile;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Native setup, respawn, anchor, and contact-topology oracle for active Ragdoll samples.
 */
final class RagdollSampleSetupParityTest {
    @Test
    void activeRagdollFixturesMatchPinnedNativeWorlds() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = RagdollBox.createScene()) {
            addWorld(lines, "ragdoll-box", scene);
            step(scene, 2);
            addStep(lines, "ragdoll-box-step2", scene);
            control(scene, "joint-friction").adjust(1);
            control(scene, "hertz").adjust(5);
            control(scene, "damping").adjust(1);
            control(scene, "respawn").activate();
            addWorld(lines, "ragdoll-box-respawn", scene);
        }
        try (SampleScene scene = RagdollMesh.createScene()) {
            addWorld(lines, "ragdoll-mesh", scene);
            step(scene, 2);
            addStep(lines, "ragdoll-mesh-step2", scene);
            control(scene, "respawn").activate();
            addWorld(lines, "ragdoll-mesh-respawn", scene);
        }
        try (SampleScene scene = RagdollPile.createScene()) {
            addWorld(lines, "ragdoll-pile", scene);
            step(scene, 2);
            addStep(lines, "ragdoll-pile-step2", scene);
        }
        try (SampleScene scene = RagdollIncline.createScene()) {
            addWorld(lines, "ragdoll-incline", scene);
            step(scene, 123);
            addStableStep(lines, "ragdoll-incline-step123", scene);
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
        b3Counters c = b3World_GetCounters(scene.worldId());
        b3AABB a = b3World_GetBounds(scene.worldId());
        lines.add(String.format(Locale.ROOT,
                "%s %016x %d %d %d %d %08x %08x %08x %08x %08x %08x", name,
                B3WorldPort.getWorldStateHashForTest(scene.worldId()), c.bodyCount,
                c.shapeCount, c.contactCount, c.jointCount, bits(a.lowerBound.x),
                bits(a.lowerBound.y), bits(a.lowerBound.z), bits(a.upperBound.x),
                bits(a.upperBound.y), bits(a.upperBound.z)));
    }

    private static void addStep(List<String> lines, String name, SampleScene scene) {
        b3Counters c = b3World_GetCounters(scene.worldId());
        lines.add(String.format(Locale.ROOT, "step %s %016x %d %d %d %d", name,
                B3WorldPort.getWorldStateHashForTest(scene.worldId()), c.bodyCount,
                c.shapeCount, c.contactCount, c.jointCount));
    }

    private static void addStableStep(List<String> lines, String name, SampleScene scene) {
        b3Counters c = b3World_GetCounters(scene.worldId());
        lines.add(String.format(Locale.ROOT, "stable-step %s %016x %d %d %d %d", name,
                B3WorldPort.getWorldStateHashForTest(scene.worldId()), c.bodyCount,
                c.shapeCount, c.contactCount, c.jointCount));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_ragdoll_sample_probe");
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
        command.add(root.resolve("tools/parity/box3d_ragdoll_sample_probe.c").toString());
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
