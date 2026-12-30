package org.ngengine.box3d4j.samples;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MassData;
import org.junit.jupiter.api.Test;

/**
 * Native structural oracle for every pinned Geometry sample fixture.
 */
final class GeometrySampleParityTest {
    @Test
    void geometryFixturesMatchPinnedNativeHullDataAndMasses() throws Exception {
        assertEquals(nativeLines(), javaLines());
    }

    private static List<String> javaLines() {
        List<String> lines = new ArrayList<>();

        BoxHullSample.State box = new BoxHullSample.State();
        addHull(lines, "box-generic", box.hull);
        addHull(lines, "box-optimized", box.box.base);
        box.transform.p.set(0.3f, -0.7f, 1.1f);
        box.rotation.set(25.0f, -40.0f, 70.0f);
        box.updateRotation();
        box.postScale.set(-1.5f, 0.75f, 2.0f);
        box.rebuild();
        addHull(lines, "box-reflected-generic", box.hull);
        addHull(lines, "box-reflected-optimized", box.box.base);
        box.close();

        HullSample.State fixed = new HullSample.State();
        addHull(lines, "fixed-hull", fixed.hull);
        fixed.close();

        HullReduction.State reduction = new HullReduction.State();
        reduction.setCount(4);
        addHull(lines, "reduction-sphere-4", reduction.hull);
        reduction.setCount(16);
        addHull(lines, "reduction-sphere-16", reduction.hull);
        reduction.setCount(128);
        addHull(lines, "reduction-sphere-128", reduction.hull);
        reduction.setType(HullReduction.State.BOX);
        reduction.setCount(16);
        addHull(lines, "reduction-box-16", reduction.hull);
        reduction.close();

        HullTransformSample.State transform = new HullTransformSample.State();
        addHull(lines, "transform-original", transform.original);
        addHull(lines, "transform-identity", transform.hull);
        transform.angles.set(25.0f, -40.0f, 70.0f);
        transform.offset.set(0.2f, -0.3f, 0.4f);
        transform.scale.set(-1.5f, 0.75f, 2.0f);
        transform.updateHull();
        addHull(lines, "transform-reflected", transform.hull);
        transform.close();

        CapsuleMass.State capsule = new CapsuleMass.State();
        for (int sides = 3; sides <= 6; ++sides) {
            capsule.createCapsuleHull(sides);
            addHull(lines, "capsule-hull-" + sides, capsule.hull);
        }
        addMass(lines, "mass-hull", capsule.hullMass());
        addMass(lines, "mass-capsule", capsule.capsuleMass());
        addMass(lines, "mass-box", capsule.boxMass());
        capsule.close();
        return lines;
    }

    private static void addHull(List<String> lines, String name, b3HullData hull) {
        if (hull == null) {
            lines.add(name + " null");
            return;
        }
        lines.add(String.format(Locale.ROOT,
                "%s %016x %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                name, hull.hash, hull.byteCount, hull.vertexCount, hull.edgeCount,
                hull.faceCount, bits(hull.surfaceArea), bits(hull.volume),
                bits(hull.innerRadius), bits(hull.center.x), bits(hull.center.y),
                bits(hull.center.z), bits(hull.aabb.lowerBound.x),
                bits(hull.aabb.lowerBound.y), bits(hull.aabb.lowerBound.z),
                bits(hull.aabb.upperBound.x), bits(hull.aabb.upperBound.y),
                bits(hull.aabb.upperBound.z)));
    }

    private static void addMass(List<String> lines, String name, b3MassData mass) {
        lines.add(String.format(Locale.ROOT,
                "%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x",
                name, bits(mass.mass), bits(mass.center.x), bits(mass.center.y),
                bits(mass.center.z), bits(mass.inertia.cx.x), bits(mass.inertia.cx.y),
                bits(mass.inertia.cx.z), bits(mass.inertia.cy.x), bits(mass.inertia.cy.y),
                bits(mass.inertia.cy.z), bits(mass.inertia.cz.x), bits(mass.inertia.cz.y),
                bits(mass.inertia.cz.z)));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static List<String> nativeLines() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_geometry_sample_probe");
        Files.createDirectories(output);
        List<String> command = new ArrayList<>();
        command.add("clang++");
        command.add("-O2");
        command.add("-ffp-contract=off");
        command.add("-DBOX3D_DISABLE_SIMD");
        command.add("-I" + root.resolve("vendor/box3d/include"));
        command.add("-I" + root.resolve("vendor/box3d/src"));
        command.add("-I" + root.resolve("vendor/box3d/shared"));
        command.add("-x");
        command.add("c");
        try (java.util.stream.Stream<Path> sources = Files.list(
                root.resolve("vendor/box3d/src"))) {
            sources.filter((java.nio.file.Path path) -> path.getFileName().toString().endsWith(".c"))
                    .sorted(Comparator.naturalOrder()).map(Path::toString).forEach(command::add);
        }
        command.add("-x");
        command.add("c++");
        command.add(root.resolve("tools/parity/box3d_geometry_sample_probe.cpp").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());
        Process process = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), text);

        process = new ProcessBuilder(executable.toString()).directory(root.toFile())
                .redirectErrorStream(true).start();
        text = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), text);
        List<String> lines = new ArrayList<>();
        for (String line : text.split("\\R")) {
            if (!line.startsWith("Box3D:")) {
                lines.add(line);
            }
        }
        return lines;
    }
}
