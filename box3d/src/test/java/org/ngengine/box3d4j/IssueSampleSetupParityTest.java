package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3HashHullData;
import static org.ngengine.box3d4j.B3.b3MulSV;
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
import org.ngengine.box3d4j.samples.IssueCapsuleMesh;
import org.ngengine.box3d4j.samples.IssueConvexJitter;
import org.ngengine.box3d4j.samples.IssueCrash;
import org.ngengine.box3d4j.samples.IssueDumpLoader;
import org.ngengine.box3d4j.samples.IssueMultiplePrismatic;
import org.ngengine.box3d4j.samples.IssueSBoxMover;
import org.ngengine.box3d4j.samples.SampleScene;
import org.junit.jupiter.api.Test;

/**
 * Native setup, control, hull-failure, and two-step topology oracle for Issues.
 */
final class IssueSampleSetupParityTest {
    @Test
    void allIssueFixturesMatchPinnedNativeSetups() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = IssueDumpLoader.createScene()) {
            addWorld(lines, "issue-dump-loader", scene);
            step2(scene);
            addStep(lines, "issue-dump-loader-step2", scene);
        }
        try (SampleScene scene = IssueCrash.createScene()) {
            addWorld(lines, "issue-crash", scene);
            scene.controls().get(0).activate();
            addWorld(lines, "issue-crash-joint", scene);
            step2(scene);
            addStep(lines, "issue-crash-step2", scene);
        }
        try (SampleScene scene = IssueMultiplePrismatic.createScene()) {
            addWorld(lines, "issue-multiple-prismatic", scene);
            step2(scene);
            addStep(lines, "issue-multiple-prismatic-step2", scene);
        }
        addHullCrash(lines);
        try (SampleScene scene = IssueConvexJitter.createScene()) {
            addWorld(lines, "issue-convex-jitter", scene);
            step2(scene);
            addStep(lines, "issue-convex-jitter-step2", scene);
        }
        try (SampleScene scene = IssueSBoxMover.createScene()) {
            addWorld(lines, "issue-sbox-mover", scene);
            step2(scene);
            addStep(lines, "issue-sbox-mover-step2", scene);
        }
        try (SampleScene scene = IssueCapsuleMesh.createScene()) {
            addWorld(lines, "issue-capsule-mesh", scene);
            step2(scene);
            addStep(lines, "issue-capsule-mesh-step2", scene);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addHullCrash(List<String> lines) {
        b3Vec3[] raw = { new b3Vec3(100, -142.292389f, 130.826111f),
                new b3Vec3(99.5354385f, -71.3011093f, 130.826111f),
                new b3Vec3(99.5930862f, -80.1112213f, -100),
                new b3Vec3(100, -142.292389f, -100),
                new b3Vec3(99.5930862f, -80.1112213f, 130.826111f) };
        b3Vec3[] points = new b3Vec3[raw.length];
        for (int i = 0; i < raw.length; ++i) {
            points[i] = b3MulSV(0.01f, raw[i]);
        }
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        b3AABB bounds = hull == null ? new b3AABB() : hull.aabb;
        lines.add(String.format(Locale.ROOT,
                "hull issue-hull-crash %016x %d %d %08x %08x %08x %08x %08x %08x",
                hull == null ? 0L : b3HashHullData(hull), hull == null ? 0 : hull.vertexCount,
                hull == null ? 0 : hull.faceCount, bits(bounds.lowerBound.x),
                bits(bounds.lowerBound.y), bits(bounds.lowerBound.z),
                bits(bounds.upperBound.x), bits(bounds.upperBound.y),
                bits(bounds.upperBound.z)));
        if (hull != null) {
            b3DestroyHull(hull);
        }
    }

    private static void step2(SampleScene scene) {
        scene.step();
        scene.step();
    }

    private static void addWorld(List<String> lines, String name, SampleScene scene) {
        b3Counters c = b3World_GetCounters(scene.worldId());
        b3AABB a = b3World_GetBounds(scene.worldId());
        lines.add(String.format(Locale.ROOT,
                "world %s %016x %d %d %d %d %08x %08x %08x %08x %08x %08x",
                name, B3WorldPort.getWorldStateHashForTest(scene.worldId()), c.bodyCount,
                c.shapeCount, c.contactCount, c.jointCount, bits(a.lowerBound.x),
                bits(a.lowerBound.y), bits(a.lowerBound.z), bits(a.upperBound.x),
                bits(a.upperBound.y), bits(a.upperBound.z)));
    }

    private static void addStep(List<String> lines, String name, SampleScene scene) {
        b3Counters c = b3World_GetCounters(scene.worldId());
        lines.add(String.format(Locale.ROOT, "step %s %d %d %d %d", name,
                c.bodyCount, c.shapeCount, c.contactCount, c.jointCount));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_issue_sample_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>();
        command.add("clang++");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        command.add("-I" + root.resolve("vendor/box3d/shared"));
        command.add("-I" + root.resolve("vendor/box3d/samples"));
        command.add("-x");
        command.add("c");
        try (java.util.stream.Stream<Path> sources = Files.list(root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted(Comparator.naturalOrder()).map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("vendor/box3d/shared/utils.c").toString());
        command.add("-x");
        command.add("c++");
        command.add(root.resolve("tools/parity/box3d_issue_sample_probe.cpp").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), text);
        Process run = new ProcessBuilder(executable.toString(),
                root.resolve("vendor/box3d/data/meshes/building.obj").toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        text = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), text);
        return text;
    }
}
