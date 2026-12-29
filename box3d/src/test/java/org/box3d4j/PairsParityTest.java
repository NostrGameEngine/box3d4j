package org.box3d4j;

import static org.box3d4j.B3.b3Body_IsValid;
import static org.box3d4j.B3.b3Contact_GetData;
import static org.box3d4j.B3.b3Contact_IsValid;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyBody;
import static org.box3d4j.B3.b3DestroyShape;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Shape_GetFilter;
import static org.box3d4j.B3.b3Shape_IsValid;
import static org.box3d4j.B3.b3Shape_SetFilter;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3.b3_kinematicBody;
import static org.box3d4j.B3.b3_staticBody;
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

final class PairsParityTest {
    @Test
    void movedProxyFilteringAndContactOwnershipMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldId id = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3ShapeDef sd = b3DefaultShapeDef();
            sd.baseMaterial.friction = .25f;
            sd.baseMaterial.restitution = .75f;
            b3BodyId bs = body(id, b3_staticBody, 0);
            b3ShapeId s0 = sphere(bs, sd, 1);
            b3BodyId ba = body(id, b3_dynamicBody, 0);
            b3ShapeId a1 = sphere(ba, sd, .5f);
            b3ShapeId a2 = sphere(ba, sd, .25f);
            b3BodyId bb = body(id, b3_dynamicBody, 1.2f);
            b3ShapeId b = sphere(bb, sd, .5f);
            b3BodyId bk = body(id, b3_kinematicBody, 0);
            b3ShapeId k = sphere(bk, sd, .4f);
            b3BodyId bf = body(id, b3_dynamicBody, 0);
            b3ShapeDef no = copy(sd);
            no.filter.maskBits = 0;
            b3ShapeId f = sphere(bf, no, .3f);
            b3BodyId bn = body(id, b3_dynamicBody, 0);
            b3ShapeDef sensor = copy(sd);
            sensor.isSensor = true;
            b3ShapeId n = sphere(bn, sensor, .3f);
            b3BroadPhase bp = B3WorldPort.getBroadPhaseForTest(id);
            l.add(fmt("ids %d %d %d %d %d %d %d moves %d", s0.index1, a1.index1, a2.index1, b.index1,
                    k.index1, f.index1, n.index1, TreeParityOutput.countMoved(bp)));
            B3WorldPort.updateBroadPhasePairsForTest(id);
            contacts(l, id, "first");
            TreeParityOutput.moved(l, bp);
            B3WorldPort.updateBroadPhasePairsForTest(id);
            contacts(l, id, "again");
            b3Filter filter = b3Shape_GetFilter(a1);
            filter.maskBits = 0;
            b3Shape_SetFilter(a1, filter, true);
            B3WorldPort.updateBroadPhasePairsForTest(id);
            contacts(l, id, "filtered");
            b3DestroyShape(a2, true);
            contacts(l, id, "shapeGone");
            b3DestroyBody(bb);
            contacts(l, id, "bodyGone");
            l.add(fmt("valid %d %d %d %d", z(b3Contact_IsValid(new b3ContactId(1, 0, 1))),
                    z(b3Shape_IsValid(a2)), z(b3Body_IsValid(bb)), z(b3Shape_IsValid(b))));
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(id);
        }
    }

    private static b3BodyId body(b3WorldId w, int type, float x) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = type;
        d.position = new b3Pos(x, 0, 0);
        return b3CreateBody(w, d);
    }

    private static b3ShapeId sphere(b3BodyId b, b3ShapeDef d, float r) {
        return b3CreateSphereShape(b, d, new b3Sphere(new b3Vec3(), r));
    }

    private static b3ShapeDef copy(b3ShapeDef s) {
        b3ShapeDef d = b3DefaultShapeDef();
        d.baseMaterial = s.baseMaterial.copy();
        d.filter = s.filter.copy();
        return d;
    }

    private static void contacts(List<String> l, b3WorldId w, String name) {
        List<b3ContactId> ids = B3WorldPort.getContactsForTest(w);
        StringBuilder s = new StringBuilder(
                fmt("%s %d pairs %d", name, ids.size(), B3WorldPort.getBroadPhaseForTest(w).pairSet.count));
        for (b3ContactId id : ids) {
            b3ContactData d = b3Contact_GetData(id);
            s.append(fmt(" %d:%d:%d-%d", id.index1, id.generation, d.shapeIdA.index1, d.shapeIdB.index1));
        }
        l.add(s.toString());
    }

    private static int z(boolean x) {
        return x ? 1 : 0;
    }

    private static String fmt(String p, Object... x) {
        return String.format(Locale.ROOT, p, x);
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_pairs_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_pairs_probe.c").toString());
        c.addAll(Arrays.asList("-pthread", "-lm", "-o", e.toString()));
        Process p = new ProcessBuilder(c).directory(r.toFile()).redirectErrorStream(true).start();
        String x = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, p.waitFor(), x);
        p = new ProcessBuilder(e.toString()).directory(r.toFile()).redirectErrorStream(true).start();
        x = new String(p.getInputStream().readAllBytes(), StandardCharsets.UTF_8).trim();
        assertEquals(0, p.waitFor(), x);
        return x;
    }
}
