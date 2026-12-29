package org.box3d4j;

import static org.box3d4j.B3.b3BroadPhase_CreateProxy;
import static org.box3d4j.B3.b3BroadPhase_DestroyProxy;
import static org.box3d4j.B3.b3BroadPhase_EnlargeProxy;
import static org.box3d4j.B3.b3BroadPhase_GetShapeIndex;
import static org.box3d4j.B3.b3BroadPhase_MoveProxy;
import static org.box3d4j.B3.b3BroadPhase_TestOverlap;
import static org.box3d4j.B3.b3CreateBroadPhase;
import static org.box3d4j.B3.b3DestroyBroadPhase;
import static org.box3d4j.B3.b3ValidateBroadPhase;
import static org.box3d4j.B3.b3_bodyTypeCount;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_kinematicBody;
import static org.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class BroadPhaseParityTest {
    @Test
    void proxyKeysMovedLeavesAndThreeTreesMatchUpstream() throws Exception {
        List<String> lines = new ArrayList<>();
        b3Capacity capacity = new b3Capacity();
        capacity.staticShapeCount = 2;
        capacity.dynamicShapeCount = 3;
        capacity.contactCount = 4;
        b3BroadPhase bp = b3CreateBroadPhase(capacity);
        int s0 = b3BroadPhase_CreateProxy(bp, b3_staticBody, box(0, 0, 0, 1), 1, 10, false);
        int s1 = b3BroadPhase_CreateProxy(bp, b3_staticBody, box(4, 0, 0, 1), 2, 11, true);
        int k0 = b3BroadPhase_CreateProxy(bp, b3_kinematicBody, box(0, 3, 0, 0.5f), 4, 20, false);
        int d0 = b3BroadPhase_CreateProxy(bp, b3_dynamicBody, box(0.5f, 0, 0, 0.75f), 8, 30, false);
        int d1 = b3BroadPhase_CreateProxy(bp, b3_dynamicBody, box(8, 0, 0, 0.5f), 16, 31, false);
        b3BroadPhase_MoveProxy(bp, d0, box(1, 0, 0, 0.75f));
        b3BroadPhase_EnlargeProxy(bp, d1, box(8, 0, 0, 1.5f));
        b3BroadPhase_DestroyProxy(bp, k0);
        int k1 = b3BroadPhase_CreateProxy(bp, b3_kinematicBody, box(-3, 0, 0, 0.5f), 32, 21, false);
        b3BroadPhase_MoveProxy(bp, s0, box(0, 0, 0, 1.25f));
        lines.add(format("keys %d %d %d %d %d %d", s0, s1, k0, d0, d1, k1));
        lines.add(format("shape %d %d %d %d %d overlap %d %d", b3BroadPhase_GetShapeIndex(bp, s0),
                b3BroadPhase_GetShapeIndex(bp, s1), b3BroadPhase_GetShapeIndex(bp, k1),
                b3BroadPhase_GetShapeIndex(bp, d0), b3BroadPhase_GetShapeIndex(bp, d1),
                b3BroadPhase_TestOverlap(bp, s0, d0) ? 1 : 0, b3BroadPhase_TestOverlap(bp, s1, d1) ? 1 : 0));
        TreeParityOutput.moved(lines, bp);
        lines.add(format("pairs %d %d", bp.pairSet.capacity, bp.pairSet.count));
        for (int type = 0; type < b3_bodyTypeCount; ++type) {
            addTree(lines, type, bp.trees[type]);
        }
        b3ValidateBroadPhase(bp);
        String expected = runProbe();
        String actual = String.join("\n", lines);
        b3DestroyBroadPhase(bp);
        assertEquals(expected, actual);
    }

    private static b3AABB box(float x, float y, float z, float e) {
        return new b3AABB(new b3Vec3(x - e, y - e, z - e), new b3Vec3(x + e, y + e, z + e));
    }

    private static void addTree(List<String> lines, int type, b3DynamicTree tree) {
        lines.add("type " + type);
        TreeParityOutput.tree(lines, tree);
    }

    private static int bits(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String format(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static String runProbe() throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path out = root.resolve("build/parity");
        Files.createDirectories(out);
        Path probe = out.resolve("box3d_broad_phase_probe");
        List<String> c = new ArrayList<>();
        c.add("clang");
        c.add("-std=c17");
        c.add("-O2");
        c.add("-ffp-contract=off");
        c.add("-DBOX3D_DISABLE_SIMD");
        c.add("-I" + root.resolve("vendor/box3d/include"));
        c.add("-I" + root.resolve("vendor/box3d/src"));
        try (java.util.stream.Stream<Path> s = Files.list(root.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(root.resolve("tools/parity/box3d_broad_phase_probe.c").toString());
        c.add("-pthread");
        c.add("-lm");
        c.add("-o");
        c.add(probe.toString());
        Process compile = new ProcessBuilder(c).directory(root.toFile()).redirectErrorStream(true).start();
        String co = new String(compile.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, compile.waitFor(), co);
        Process run = new ProcessBuilder(probe.toString()).directory(root.toFile()).redirectErrorStream(true)
                .start();
        String o = new String(run.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, run.waitFor(), o);
        return o;
    }
}
