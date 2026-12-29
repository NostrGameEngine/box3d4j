package org.box3d4j.samples;

import static org.box3d4j.B3.b3MakeFeatureId;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.box3d4j.b3LocalManifold;
import org.box3d4j.b3LocalManifoldPoint;
import org.box3d4j.b3SATCache;
import org.box3d4j.b3SimplexCache;
import org.junit.jupiter.api.Test;

/**
 * Exact setup, manifold, feature-id, and cache parity for the nine upstream samples.
 */
final class ManifoldSampleSetupParityTest {
    @Test
    void sampleSetupsAndCacheTrajectoriesMatchUpstreamBitForBit() throws Exception {
        List<String> lines = new ArrayList<>();

        addDefault(lines, "sphere-sphere", ManifoldSampleSupport.Kind.SPHERE_SPHERE);
        addDefault(lines, "capsule-sphere", ManifoldSampleSupport.Kind.CAPSULE_SPHERE);
        addCached(lines, "hull-sphere", ManifoldSampleSupport.Kind.HULL_SPHERE, false);
        addDefault(lines, "triangle-sphere", ManifoldSampleSupport.Kind.TRIANGLE_SPHERE);
        addDefault(lines, "capsule-capsule", ManifoldSampleSupport.Kind.CAPSULE_CAPSULE);
        addCached(lines, "capsule-hull", ManifoldSampleSupport.Kind.CAPSULE_HULL, false);
        addCached(lines, "triangle-capsule", ManifoldSampleSupport.Kind.TRIANGLE_CAPSULE, false);
        addCached(lines, "hull-hull", ManifoldSampleSupport.Kind.HULL_HULL, true);
        addCached(lines, "triangle-hull", ManifoldSampleSupport.Kind.TRIANGLE_HULL, true);

        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addDefault(List<String> lines, String label,
            ManifoldSampleSupport.Kind kind) {
        ManifoldSampleSupport.State state = new ManifoldSampleSupport.State(kind);
        try {
            lines.add(format(label, state));
        } finally {
            state.close();
        }
    }

    private static void addCached(List<String> lines, String label,
            ManifoldSampleSupport.Kind kind,
            boolean manualFeatures) {
        ManifoldSampleSupport.State state = new ManifoldSampleSupport.State(kind);
        try {
            lines.add(format(label, state));
            state.setUseCache(true);
            lines.add(format(label + "-cached", state));
            if (manualFeatures) {
                state.setManualFeature(1);
                lines.add(format(label + "-face-a", state));
                state.setManualFeature(2);
                lines.add(format(label + "-face-b", state));
                state.setManualFeature(3);
                lines.add(format(label + "-edge", state));
            }
        } finally {
            state.close();
        }
    }

    private static String format(String label, ManifoldSampleSupport.State state) {
        b3LocalManifold manifold = state.manifold;
        b3SimplexCache simplex = state.simplexCache;
        b3SATCache sat = state.satCache;
        StringBuilder line = new StringBuilder(String.format(Locale.ROOT,
                "%s %d %08x %08x %08x %08x %08x %08x %d %08x %d %d %d %d %d %08x %d %d %d %d %d %08x",
                label, manifold.pointCount,
                bits(manifold.normal.x), bits(manifold.normal.y), bits(manifold.normal.z),
                bits(manifold.triangleNormal.x), bits(manifold.triangleNormal.y),
                bits(manifold.triangleNormal.z), manifold.feature,
                bits(manifold.squaredDistance), manifold.triangleIndex, manifold.i1,
                manifold.i2, manifold.i3, manifold.triangleFlags,
                bits(sat.separation), sat.type, sat.indexA, sat.indexB, sat.hit,
                simplex.count, bits(simplex.metric)));
        for (int i = 0; i < 4; ++i) {
            line.append(String.format(Locale.ROOT, " %d %d",
                    simplex.indexA[i], simplex.indexB[i]));
        }
        for (int i = 0; i < manifold.pointCount; ++i) {
            b3LocalManifoldPoint point = manifold.points[i];
            line.append(String.format(Locale.ROOT,
                    " %08x %08x %08x %08x %d %d %d %d %08x %d",
                    bits(point.point.x), bits(point.point.y), bits(point.point.z),
                    bits(point.separation), point.pair.owner1, point.pair.index1,
                    point.pair.owner2, point.pair.index2,
                    b3MakeFeatureId(point.pair), point.triangleIndex));
        }
        return line.toString();
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDirectory = root.resolve("build/parity");
        Files.createDirectories(outputDirectory);
        Path executable = outputDirectory.resolve("box3d_manifold_sample_probe");
        List<String> command = new ArrayList<>();
        command.add("clang");
        command.add("-std=c17");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> stream = Files.list(root.resolve("vendor/box3d/src"))) {
            stream.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted().map(Path::toString).forEach(command::add);
        }
        command.add(root.resolve("tools/parity/box3d_manifold_sample_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());

        Process compile = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String compileOutput = new String(compile.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), compileOutput);

        Process run = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        String output = new String(run.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
