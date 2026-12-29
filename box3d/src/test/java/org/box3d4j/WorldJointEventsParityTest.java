package org.box3d4j;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Joint_SetForceThreshold;
import static org.box3d4j.B3.b3Joint_SetTorqueThreshold;
import static org.box3d4j.B3.b3World_GetJointEvents;
import static org.box3d4j.B3.b3World_Step;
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

final class WorldJointEventsParityTest {
    @Test
    void thresholdsAndOrderingMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldDef wd = b3DefaultWorldDef();
        wd.gravity = new b3Vec3();
        wd.enableSleep = false;
        b3WorldId w = b3CreateWorld(wd);
        b3BodyId a = b3CreateBody(w, b3DefaultBodyDef());
        b3BodyId b = D(w, new b3Pos(1, 0, 0));
        b3BodyId c = D(w, new b3Pos(0, 1, 0));
        b3DistanceJointDef d = b3DefaultDistanceJointDef();
        l.add(f("defaults %08x %08x", B(d.base.forceThreshold), B(d.base.torqueThreshold)));
        d.base.bodyIdA = a;
        d.base.bodyIdB = b;
        d.base.forceThreshold = 0;
        b3JointId j1 = b3CreateDistanceJoint(w, d);
        d = b3DefaultDistanceJointDef();
        d.base.bodyIdA = a;
        d.base.bodyIdB = c;
        b3JointId j2 = b3CreateDistanceJoint(w, d);
        b3World_Step(w, 1f / 60, 4);
        P(l, "first", b3World_GetJointEvents(w));
        b3Joint_SetForceThreshold(j1, Float.MAX_VALUE);
        b3Joint_SetForceThreshold(j2, 0);
        b3World_Step(w, 1f / 60, 4);
        P(l, "second", b3World_GetJointEvents(w));
        b3Joint_SetForceThreshold(j1, 0);
        b3Joint_SetTorqueThreshold(j2, 0);
        b3World_Step(w, 1f / 60, 4);
        P(l, "both", b3World_GetJointEvents(w));
        b3DestroyWorld(w);
        assertEquals(probe(), String.join("\n", l));
    }

    private static b3BodyId D(b3WorldId w, b3Pos p) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = b3_dynamicBody;
        d.position = p;
        b3BodyId b = b3CreateBody(w, d);
        b3CreateSphereShape(b, b3DefaultShapeDef(), new b3Sphere(new b3Vec3(), .25f));
        return b;
    }

    private static void P(List<String> l, String n, b3JointEvents e) {
        l.add(f("%s %d %d %d", n, e.count, e.count > 0 ? e.jointEvents[0].jointId.index1 : 0,
                e.count > 1 ? e.jointEvents[1].jointId.index1 : 0));
    }

    private static int B(float v) {
        return Float.floatToRawIntBits(v);
    }

    private static String f(String p, Object... v) {
        return String.format(Locale.ROOT, p, v);
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_world_joint_events_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_world_joint_events_probe.c").toString());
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
