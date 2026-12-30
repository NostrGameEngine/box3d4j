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
import org.ngengine.box3d4j.samples.BasicMover;
import org.ngengine.box3d4j.samples.CapsulePlane;
import org.ngengine.box3d4j.samples.MoverOverlap;
import org.ngengine.box3d4j.samples.RigidBodyCharacter;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Exact setup-state oracle for the direct Character sample ports.
 */
final class CharacterSetupParityTest {
    @Test
    void characterSetupsMatchPinnedNativeWorldState() throws Exception {
        List<String> javaLines = new ArrayList<>();
        try (SampleScene scene = CapsulePlane.createScene()) {
            add(javaLines, "capsule-plane-world", scene);
        }
        try (SampleScene scene = MoverOverlap.createScene()) {
            add(javaLines, "mover-overlap", scene);
        }
        try (SampleScene scene = BasicMover.createScene()) {
            add(javaLines, "basic-mover", scene);
        }
        try (SampleScene scene = RigidBodyCharacter.createScene()) {
            add(javaLines, "rigid-body-character", scene);
        }

        assertEquals(nativeLines(), javaLines);
    }

    private static void add(List<String> lines, String name, SampleScene scene) {
        b3Counters counters = b3World_GetCounters(scene.worldId());
        b3AABB bounds = b3World_GetBounds(scene.worldId());
        lines.add(String.format(Locale.ROOT,
                "%s %016x %d %d %d %d %08x %08x %08x %08x %08x %08x",
                name, B3WorldPort.getWorldStateHashForTest(scene.worldId()),
                counters.bodyCount, counters.shapeCount, counters.contactCount,
                counters.jointCount, Float.floatToRawIntBits(bounds.lowerBound.x),
                Float.floatToRawIntBits(bounds.lowerBound.y),
                Float.floatToRawIntBits(bounds.lowerBound.z),
                Float.floatToRawIntBits(bounds.upperBound.x),
                Float.floatToRawIntBits(bounds.upperBound.y),
                Float.floatToRawIntBits(bounds.upperBound.z)));
    }

    private static List<String> nativeLines() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_character_setup_probe");
        Files.createDirectories(output);

        List<String> command = new ArrayList<>();
        command.add("clang++");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        command.add("-I" + root.resolve("vendor/box3d/samples"));
        command.add("-x");
        command.add("c");
        try (java.util.stream.Stream<Path> sources = Files.list(
                root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted(Comparator.naturalOrder()).map(Path::toString).forEach(command::add);
        }
        command.add("-x");
        command.add("c++");
        command.add(root.resolve("tools/parity/box3d_character_setup_probe.cpp").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());

        Process process = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);

        process = new ProcessBuilder(executable.toString(), root.resolve(
                "vendor/box3d/data/meshes").toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        return List.of(text.split("\\R"));
    }
}
