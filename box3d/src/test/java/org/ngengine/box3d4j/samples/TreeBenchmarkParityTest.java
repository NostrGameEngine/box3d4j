package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEFAULT_MASK_BITS;
import static org.ngengine.box3d4j.B3.b3ClosestPointToAABB;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetAABB;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetAreaRatio;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetHeight;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetRootBounds;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Query;
import static org.ngengine.box3d4j.B3.b3DynamicTree_QueryClosest;
import static org.ngengine.box3d4j.B3.b3DynamicTree_RayCast;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3DynamicTree;
import org.ngengine.box3d4j.b3RayCastInput;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3TreeNode;
import org.ngengine.box3d4j.b3TreeProxy;
import org.ngengine.box3d4j.b3TreeStats;
import org.ngengine.box3d4j.b3Vec3;
import org.junit.jupiter.api.Test;

/**
 * Structural and traversal oracle for the pinned Tree / Benchmark datasets.
 */
final class TreeBenchmarkParityTest {
    @Test
    void allDatasetsQueriesAndTopDownRebuildMatchNative() throws Exception {
        List<String> lines = new ArrayList<>();
        try (TreeBenchmark.State state = new TreeBenchmark.State()) {
            for (int fileIndex = 0; fileIndex < 3; ++fileIndex) {
                state.fileIndex = fileIndex;
                state.createTree();
                addTree(lines, "initial", TreeBenchmark.State.FILE_NAMES[fileIndex], state.tree);
                addQueries(lines, TreeBenchmark.State.FILE_NAMES[fileIndex], state);
                if (fileIndex == 0) {
                    state.topDown();
                    addTree(lines, "top-down", TreeBenchmark.State.FILE_NAMES[fileIndex],
                            state.tree);
                }
            }
        }
        assertEquals(runProbe(), String.join("\n", lines));
    }

    private static void addTree(List<String> lines, String phase, String name,
            b3DynamicTree tree) {
        b3AABB bounds = b3DynamicTree_GetRootBounds(tree);
        lines.add(format("tree %s %s %d %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %016x",
                phase, name, tree.proxyCount, tree.nodeEnd, tree.nodeCapacity, tree.pairFreeList,
                b3DynamicTree_GetHeight(tree), bits(b3DynamicTree_GetAreaRatio(tree)),
                bits(bounds.lowerBound.x), bits(bounds.lowerBound.y), bits(bounds.lowerBound.z),
                bits(bounds.upperBound.x), bits(bounds.upperBound.y), bits(bounds.upperBound.z),
                hashTree(tree)));
    }

    private static void addQueries(List<String> lines, String name,
            TreeBenchmark.State state) {
        long[] hash = { FNV_OFFSET };
        int[] count = { 0 };
        TreeBenchmark.Ray ray = state.rays[0];
        b3TreeStats stats = b3DynamicTree_RayCast(state.tree,
                new b3RayCastInput(ray.origin, ray.translation, 1.0f), B3_DEFAULT_MASK_BITS,
                false, (b3RayCastInput input, int proxyId, long userData, Object context) -> {
                    hash[0] = mix(mix(hash[0], unsigned(proxyId)), userData);
                    ++count[0];
                    return 1.0f;
                }, null);
        lines.add(format("ray %s %d %d %d %016x", name, stats.nodeVisits,
                stats.leafVisits, count[0], hash[0]));

        hash[0] = FNV_OFFSET;
        count[0] = 0;
        stats = b3DynamicTree_Query(state.tree, state.overlapQueries[0],
                B3_DEFAULT_MASK_BITS, false, (int proxyId, long userData, Object context) -> {
                    hash[0] = mix(mix(hash[0], unsigned(proxyId)), userData);
                    ++count[0];
                    return true;
                }, null);
        lines.add(format("overlap %s %d %d %d %016x", name, stats.nodeVisits,
                stats.leafVisits, count[0], hash[0]));

        b3Sphere query = state.closestPointQueries[0];
        float[] distance = { query.radius * query.radius };
        b3Vec3[] closest = { query.center.copy() };
        boolean[] haveClosest = { false };
        hash[0] = FNV_OFFSET;
        count[0] = 0;
        stats = b3DynamicTree_QueryClosest(state.tree, query.center,
                B3_DEFAULT_MASK_BITS, false, (float minimum, int proxyId, long userData, Object context) -> {
                    hash[0] = mix(mix(hash[0], unsigned(proxyId)), userData);
                    ++count[0];
                    b3AABB bounds = b3DynamicTree_GetAABB(state.tree, proxyId);
                    b3Vec3 candidate = b3ClosestPointToAABB(query.center, bounds);
                    float candidateDistance = b3DistanceSquared(query.center, candidate);
                    if (candidateDistance < minimum) {
                        closest[0] = candidate;
                        haveClosest[0] = true;
                    }
                    return candidateDistance;
                }, null, distance);
        lines.add(format("closest %s %d %d %d %016x %d %08x %08x %08x %08x",
                name, stats.nodeVisits, stats.leafVisits, count[0], hash[0],
                haveClosest[0] ? 1 : 0, bits(distance[0]), bits(closest[0].x),
                bits(closest[0].y), bits(closest[0].z)));
    }

    private static long hashTree(b3DynamicTree tree) {
        long hash = mix(FNV_OFFSET, tree.version);
        hash = mix(hash, unsigned(tree.nodeEnd));
        hash = mix(hash, unsigned(tree.nodeCapacity));
        hash = mix(hash, unsigned(tree.pairFreeList));
        hash = mix(hash, unsigned(tree.proxyCount));
        hash = mix(hash, unsigned(tree.proxyCapacity));
        hash = mix(hash, unsigned(tree.proxyFreeList));

        for (int i = 0; i < tree.nodeEnd; ++i) {
            b3TreeNode node = tree.nodes[i];
            hash = mix(hash, unsigned(node.flagIndex));
            hash = mix(hash, unsigned(node.isLeaf() ? node.shapeIndex : node.height));
            hash = mix(hash, unsigned(bits(node.aabb.lowerBound.x)));
            hash = mix(hash, unsigned(bits(node.aabb.lowerBound.y)));
            hash = mix(hash, unsigned(bits(node.aabb.lowerBound.z)));
            hash = mix(hash, unsigned(bits(node.aabb.upperBound.x)));
            hash = mix(hash, unsigned(bits(node.aabb.upperBound.y)));
            hash = mix(hash, unsigned(bits(node.aabb.upperBound.z)));
            hash = mix(hash, unsigned(tree.parents[i]));
        }
        for (b3TreeProxy proxy : tree.proxies) {
            hash = mix(hash, proxy.userData);
            hash = mix(hash, proxy.categoryBits);
            hash = mix(hash, unsigned(proxy.node));
            hash = mix(hash, unsigned(proxy.next));
        }
        return hash;
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Path executable = output.resolve("box3d_tree_sample_probe");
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
        command.add(root.resolve("tools/parity/box3d_tree_sample_probe.c").toString());
        command.add("-pthread");
        command.add("-lm");
        command.add("-o");
        command.add(executable.toString());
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

    private static final long FNV_OFFSET = 1469598103934665603L;

    private static long mix(long hash, long value) {
        return (hash ^ value) * 1099511628211L;
    }

    private static long unsigned(int value) {
        return Integer.toUnsignedLong(value);
    }

    private static int bits(float value) {
        return Float.floatToRawIntBits(value);
    }

    private static String format(String pattern, Object... values) {
        return String.format(Locale.ROOT, pattern, values);
    }
}
