package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3GetHeight;
import static org.ngengine.box3d4j.B3.b3Shape_GetMesh;
import static org.ngengine.box3d4j.B3.b3World_GetBounds;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.samples.BigBoxMesh;
import org.ngengine.box3d4j.samples.BoxMesh;
import org.ngengine.box3d4j.samples.HollowBox;
import org.ngengine.box3d4j.samples.MeshCreationBenchmark;
import org.ngengine.box3d4j.samples.MeshReflection;
import org.ngengine.box3d4j.samples.MeshViewer;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.VoxelMesh;
import org.junit.jupiter.api.Test;

/**
 * Native setup, solver, rebuild, and BVH oracle for all seven Mesh samples.
 */
final class MeshSampleSetupParityTest {
    @Test
    void meshSamplesMatchPinnedNativeSetupsAndControlledTrajectories() throws Exception {
        List<String> lines = new ArrayList<>();
        try (SampleScene scene = BigBoxMesh.createScene()) {
            addWorld(lines, "big-box", scene);
            step2(scene);
            addStep(lines, "big-box-step2", scene);
            control(scene, "scale-x").adjust(-25);
            control(scene, "scale-z").adjust(-5);
            control(scene, "shape").adjust(-2);
            addWorld(lines, "big-box-mutated", scene);
        }
        try (SampleScene scene = BoxMesh.createScene()) {
            addWorld(lines, "box", scene);
            step2(scene);
            addStep(lines, "box-step2", scene);
            control(scene, "scale-x").adjust(-20);
            control(scene, "scale-z").adjust(5);
            control(scene, "shape").adjust(-2);
            addWorld(lines, "box-mutated", scene);
        }
        try (SampleScene scene = MeshViewer.createScene()) {
            addMesh(lines, "viewer-default", onlyMesh(scene));
            control(scene, "index").adjust(1);
            control(scene, "split").adjust(1);
            control(scene, "concave-edges").activate();
            control(scene, "weld-vertices").activate();
            control(scene, "tolerance").adjust(5);
            addMesh(lines, "viewer-mutated", onlyMesh(scene));
        }
        MeshCreationBenchmark.Result benchmark = MeshCreationBenchmark.run(1);
        lines.add(String.format(Locale.ROOT, "benchmark %d %d",
                benchmark.triangleCount, benchmark.meshCount));
        try (SampleScene scene = VoxelMesh.createScene()) {
            addWorld(lines, "voxel", scene);
            step2(scene);
            addStep(lines, "voxel-step2", scene);
        }
        try (SampleScene scene = HollowBox.createScene()) {
            addWorld(lines, "hollow", scene);
            step2(scene);
            addStep(lines, "hollow-step2", scene);
        }
        try (SampleScene scene = MeshReflection.createScene()) {
            addWorld(lines, "reflection", scene);
            control(scene, "sign-x").adjust(1);
            control(scene, "sign-y").adjust(-1);
            addWorld(lines, "reflection-mutated", scene);
            step2(scene);
            addStep(lines, "reflection-step2", scene);
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void step2(SampleScene scene) {
        scene.step();
        scene.step();
    }

    private static SampleControl control(SampleScene scene, String id) {
        return scene.controls().stream().filter(value -> id.equals(value.id))
                .findFirst().orElseThrow();
    }

    private static b3MeshData onlyMesh(SampleScene scene) {
        List<b3ShapeId> shapes = new ArrayList<>();
        b3World_OverlapAABB(scene.worldId(), b3World_GetBounds(scene.worldId()),
                b3DefaultQueryFilter(), (b3ShapeId shape, Object context) -> {
                    shapes.add(shape);
                    return true;
                }, null);
        assertEquals(1, shapes.size());
        return b3Shape_GetMesh(shapes.get(0)).data;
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
        lines.add(String.format(Locale.ROOT, "step %s %016x %d %d %d %d", name,
                B3WorldPort.getWorldStateHashForTest(scene.worldId()), counters.bodyCount,
                counters.shapeCount, counters.contactCount, counters.jointCount));
    }

    private static void addMesh(List<String> lines, String name, b3MeshData mesh) {
        lines.add(String.format(Locale.ROOT,
                "mesh %s %016x %d %d %d %d %d %d %d %08x %08x %08x %08x %08x %08x %08x",
                name, mesh.hash, mesh.byteCount, mesh.vertexCount, mesh.triangleCount,
                mesh.materialCount, mesh.nodeCount, b3GetHeight(mesh), mesh.degenerateCount,
                bits(mesh.surfaceArea), bits(mesh.bounds.lowerBound.x),
                bits(mesh.bounds.lowerBound.y), bits(mesh.bounds.lowerBound.z),
                bits(mesh.bounds.upperBound.x), bits(mesh.bounds.upperBound.y),
                bits(mesh.bounds.upperBound.z)));
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_mesh_sample_probe");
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
        command.add(root.resolve("vendor/box3d/shared/human.c").toString());
        command.add("-x");
        command.add("c++");
        command.add(root.resolve("tools/parity/box3d_mesh_sample_probe.cpp").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile())
                .redirectErrorStream(true).start();
        String outputText = new String(compile.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), outputText);
        Process run = new ProcessBuilder(executable.toString(),
                root.resolve("vendor/box3d/data/meshes").toString())
                .directory(root.toFile()).redirectErrorStream(true).start();
        outputText = new String(run.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), outputText);
        return outputText;
    }
}
