package org.box3d4j;

import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyJoint;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3World_GetCounters;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class WorldIslandParityTest {
    @Test
    void countersExposePersistentMergeAndSplitLikeUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldDef d = b3DefaultWorldDef();
        d.gravity = new b3Vec3();
        b3WorldId w = b3CreateWorld(d);
        b3BodyId a = D(w, 0);
        b3BodyId b = D(w, 1);
        b3BodyId c = D(w, 2);
        P(l, "initial", w);
        b3JointId ab = J(w, a, b);
        b3JointId bc = J(w, b, c);
        P(l, "merged", w);
        b3DestroyJoint(bc, true);
        P(l, "dirty", w);
        b3Body_SetAwake(c, false);
        P(l, "split2", w);
        b3DestroyJoint(ab, true);
        b3Body_SetAwake(b, false);
        P(l, "split3", w);
        b3DestroyWorld(w);
        assertEquals(probe(), String.join("\n", l));
    }

    private static b3BodyId D(b3WorldId w, float x) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = b3_dynamicBody;
        d.position = new b3Pos(x, 0, 0);
        return b3CreateBody(w, d);
    }

    private static b3JointId J(b3WorldId w, b3BodyId a, b3BodyId b) {
        b3DistanceJointDef d = b3DefaultDistanceJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.length = 1;
        return b3CreateDistanceJoint(w, d);
    }

    private static void P(List<String> l, String n, b3WorldId w) {
        b3Counters c = b3World_GetCounters(w);
        l.add(String.format(Locale.ROOT, "%s %d %d %d %d %d", n, c.bodyCount, c.shapeCount, c.contactCount,
                c.jointCount, c.islandCount));
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_island_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_island_probe.c").toString());
        c.addAll(Arrays.asList("-pthread", "-lm", "-o", e.toString()));
        Process p = new ProcessBuilder(c).directory(r.toFile()).redirectErrorStream(true).start();
        String z = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), z);
        p = new ProcessBuilder(e.toString()).directory(r.toFile()).redirectErrorStream(true).start();
        z = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), z);
        return z;
    }
}
