package org.box3d4j;

import static org.box3d4j.B3.B3_LINEAR_SLOP;
import static org.box3d4j.B3.b3Clamp;
import static org.box3d4j.B3.b3DynamicTree_BoxCast;
import static org.box3d4j.B3.b3DynamicTree_Create;
import static org.box3d4j.B3.b3DynamicTree_CreateProxy;
import static org.box3d4j.B3.b3DynamicTree_DestroyProxy;
import static org.box3d4j.B3.b3DynamicTree_EnlargeProxy;
import static org.box3d4j.B3.b3DynamicTree_GetAABB;
import static org.box3d4j.B3.b3DynamicTree_Load;
import static org.box3d4j.B3.b3DynamicTree_MoveProxy;
import static org.box3d4j.B3.b3DynamicTree_Query;
import static org.box3d4j.B3.b3DynamicTree_QueryClosest;
import static org.box3d4j.B3.b3DynamicTree_RayCast;
import static org.box3d4j.B3.b3DynamicTree_Rebuild;
import static org.box3d4j.B3.b3DynamicTree_Save;
import static org.box3d4j.B3.b3DynamicTree_SetCategoryBits;
import static org.box3d4j.B3.b3DynamicTree_Validate;
import static org.box3d4j.B3.b3DynamicTree_ValidateNoMoved;
import static org.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.box3d4j.B3.b3LengthSquared;
import static org.box3d4j.B3.b3MinFloat;
import static org.box3d4j.B3.b3Sub;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class DynamicTreeParityTest {
    @Test
    void symmetricThreeProxyRootMatchesUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3DynamicTree tree = b3DynamicTree_Create(16);
        float radius = 0.25f;
        float halfExtent = radius + 4.0f * B3_LINEAR_SLOP()
                + b3MinFloat(0.05f * b3GetLengthUnitsPerMeter(), 0.125f * radius);
        for (int i = 0; i < 3; ++i) {
            float x = 2.0f * i;
            int id = b3DynamicTree_CreateProxy(tree,
                    new b3AABB(new b3Vec3(x - halfExtent, -halfExtent, -halfExtent),
                            new b3Vec3(x + halfExtent, halfExtent, halfExtent)),
                    1L, i);
            lines.add(format("id %d %d", i, id));
        }
        addTree(lines, tree);
        lines.add(format("rebuild %d", b3DynamicTree_Rebuild(tree, false)));
        addTree(lines, tree);
        assertEquals(runProbe("three"), String.join("\n", lines));
    }

    @Test
    void allocationSahRotationsGrowthMutationAndFreeListMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3DynamicTree tree = b3DynamicTree_Create(2);
        int[] ids = new int[20];
        for (int i = 0; i < ids.length; ++i) {
            ids[i] = b3DynamicTree_CreateProxy(tree, box(i), 1L << (i % 8), 1000L + i);
            lines.add(format("id %d %d", i, ids[i]));
        }
        b3DynamicTree_MoveProxy(tree, ids[3],
                new b3AABB(new b3Vec3(8, -1, -2), new b3Vec3(9, 1, -1)));
        b3AABB enlarged = box(5);
        enlarged.lowerBound.x -= 1.0f;
        enlarged.upperBound.z += 2.0f;
        b3DynamicTree_EnlargeProxy(tree, ids[5], enlarged);
        b3DynamicTree_SetCategoryBits(tree, ids[7], 0xA5A5L);
        b3DynamicTree_DestroyProxy(tree, ids[1]);
        b3DynamicTree_DestroyProxy(tree, ids[9]);
        int reuse1 = b3DynamicTree_CreateProxy(tree,
                new b3AABB(new b3Vec3(-9, -2, 4), new b3Vec3(-8, 0, 5)), 0x100L, 2001L);
        int reuse2 = b3DynamicTree_CreateProxy(tree,
                new b3AABB(new b3Vec3(3, -3, 8), new b3Vec3(4, -2, 9)), 0x200L, 2002L);
        lines.add(format("reuse %d %d", reuse1, reuse2));
        b3DynamicTree_Validate(tree);
        addTraversals(lines, tree);
        addTree(lines, tree);
        lines.add(format("rebuild-partial %d", b3DynamicTree_Rebuild(tree, false)));
        b3DynamicTree_ValidateNoMoved(tree);
        addTree(lines, tree);
        lines.add(format("rebuild-full %d", b3DynamicTree_Rebuild(tree, true)));
        b3DynamicTree_ValidateNoMoved(tree);
        addTree(lines, tree);
        Path outputDir = new File(".").getCanonicalFile().toPath().resolve("build/parity");
        Files.createDirectories(outputDir);
        Path treeFile = outputDir.resolve("java_dynamic_tree.bin");
        b3DynamicTree_Save(tree, treeFile.toString());
        byte[] bytes = Files.readAllBytes(treeFile);
        long hash = 1469598103934665603L;
        for (byte value : bytes) {
            hash ^= value & 0xFFL;
            hash *= 1099511628211L;
        }
        lines.add(format("save %d %016x", bytes.length, hash));
        b3DynamicTree loaded = b3DynamicTree_Load(treeFile.toString(), 2.0f);
        b3DynamicTree_Validate(loaded);
        addTree(lines, loaded);
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addTraversals(List<String> lines, b3DynamicTree tree) {
        int[] queryCount = { 0 };
        b3TreeStats stats = b3DynamicTree_Query(tree,
                new b3AABB(new b3Vec3(-4.5f, -1, -5), new b3Vec3(4.5f, 1.5f, 5)), 0x25L, false,
                (int proxyId, long userData, Object context) -> {
                    lines.add(format("query %d %d %d", queryCount[0]++, proxyId, userData));
                    return true;
                }, null);
        lines.add(format("query-stats %d %d %d", stats.nodeVisits, stats.leafVisits, queryCount[0]));

        b3Vec3 point = new b3Vec3(0.25f, 0.2f, -0.5f);
        int[] closestCount = { 0 };
        float[] minimum = { 1000.0f };
        stats = b3DynamicTree_QueryClosest(tree, point, -1L, false,
                (float current, int proxyId, long userData, Object context) -> {
                    b3AABB a = b3DynamicTree_GetAABB(tree, proxyId);
                    b3Vec3 q = b3Clamp(point, a.lowerBound, a.upperBound);
                    float distance = b3LengthSquared(b3Sub(point, q));
                    lines.add(format("closest %d %d %d %08x %08x", closestCount[0]++, proxyId,
                            userData, bits(current), bits(distance)));
                    return distance;
                }, null, minimum);
        lines.add(format("closest-stats %d %d %d %08x", stats.nodeVisits, stats.leafVisits,
                closestCount[0], bits(minimum[0])));

        int[] rayCount = { 0 };
        stats = b3DynamicTree_RayCast(tree,
                new b3RayCastInput(new b3Vec3(-12, 0, -10), new b3Vec3(25, 0, 20), 1), -1L, false,
                (b3RayCastInput input, int proxyId, long userData, Object context) -> {
                    int count = rayCount[0]++;
                    float value = count == 0 ? 0.75f : (count == 1 ? 0.45f : -1.0f);
                    lines.add(format("ray %d %d %d %08x %08x", count, proxyId, userData,
                            bits(input.maxFraction), bits(value)));
                    return value;
                }, null);
        lines.add(format("ray-stats %d %d %d", stats.nodeVisits, stats.leafVisits, rayCount[0]));

        int[] boxCount = { 0 };
        stats = b3DynamicTree_BoxCast(tree,
                new b3BoxCastInput(new b3AABB(new b3Vec3(-12.5f, -0.4f, -10.5f),
                        new b3Vec3(-11.5f, 0.4f, -9.5f)), new b3Vec3(25, 0, 20), 1),
                -1L, false,
                (b3BoxCastInput input, int proxyId, long userData, Object context) -> {
                    int count = boxCount[0]++;
                    float value = count == 0 ? 0.8f : (count == 1 ? 0.5f : -1.0f);
                    lines.add(format("box %d %d %d %08x %08x", count, proxyId, userData,
                            bits(input.maxFraction), bits(value)));
                    return value;
                }, null);
        lines.add(format("box-stats %d %d %d", stats.nodeVisits, stats.leafVisits, boxCount[0]));
    }

    private static b3AABB box(int i) {
        float x = (i * 7) % 11 - 5.0f;
        float y = 0.25f * ((i * 5) % 7) - 0.5f;
        float z = (i * 3) % 13 - 6.0f;
        float ex = 0.2f + 0.05f * (i % 4);
        float ey = 0.3f + 0.03f * (i % 3);
        float ez = 0.25f + 0.04f * (i % 5);
        return new b3AABB(new b3Vec3(x - ex, y - ey, z - ez), new b3Vec3(x + ex, y + ey, z + ez));
    }

    private static void addTree(List<String> lines, b3DynamicTree tree) {
        TreeParityOutput.tree(lines, tree);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }

    private static String runProbe(String... arguments) throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path outputDir = root.resolve("build/parity");
        Files.createDirectories(outputDir);
        Path probe = outputDir.resolve("box3d_dynamic_tree_probe");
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
        command.add(root.resolve("tools/parity/box3d_dynamic_tree_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(probe.toString());
        Process compile = new ProcessBuilder(command).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String compileOutput = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), compileOutput);
        List<String> runCommand = new ArrayList<>();
        runCommand.add(probe.toString());
        java.util.Collections.addAll(runCommand, arguments);
        Process run = new ProcessBuilder(runCommand).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String output = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), output);
        return output;
    }
}
