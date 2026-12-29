package org.box3d4j;

import static org.box3d4j.B3.b3Body_SetTransform;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Shape_GetSensorData;
import static org.box3d4j.B3.b3World_GetContactEvents;
import static org.box3d4j.B3.b3World_GetSensorEvents;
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

final class EventsParityTest {
    @Test
    void contactAndSensorBeginPersistEndAndReentryMatchUpstream() throws Exception {
        List<String> l = new ArrayList<>();
        b3WorldId w = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef st = b3DefaultBodyDef();
            b3ShapeDef solid = b3DefaultShapeDef();
            solid.enableContactEvents = true;
            b3BodyId sb = b3CreateBody(w, st);
            b3CreateSphereShape(sb, solid, new b3Sphere(new b3Vec3(), 1));
            b3BodyId sensorBody = b3CreateBody(w, st);
            b3ShapeDef sensorDef = b3DefaultShapeDef();
            sensorDef.isSensor = true;
            sensorDef.enableSensorEvents = true;
            b3ShapeId sensor = b3CreateSphereShape(sensorBody, sensorDef, new b3Sphere(new b3Vec3(), 2));
            b3BodyDef dy = b3DefaultBodyDef();
            dy.type = b3_dynamicBody;
            dy.position = new b3Pos(.5f, 0, 0);
            b3BodyId visitor = b3CreateBody(w, dy);
            b3ShapeDef visitorDef = b3DefaultShapeDef();
            visitorDef.enableContactEvents = true;
            visitorDef.enableSensorEvents = true;
            b3CreateSphereShape(visitor, visitorDef, new b3Sphere(new b3Vec3(), .5f));
            step(l, w, sensor, "first");
            step(l, w, sensor, "second");
            b3Body_SetTransform(visitor, new b3Pos(5, 0, 0), b3Quat_identity);
            step(l, w, sensor, "away");
            b3Body_SetTransform(visitor, new b3Pos(.5f, 0, 0), b3Quat_identity);
            step(l, w, sensor, "back");
            assertEquals(probe(), String.join("\n", l));
        } finally {
            b3DestroyWorld(w);
        }
    }

    private static void step(List<String> l, b3WorldId w, b3ShapeId sensor, String n) {
        B3WorldPort.stepZeroForTest(w);
        b3ContactEvents c = b3World_GetContactEvents(w);
        b3SensorEvents s = b3World_GetSensorEvents(w);
        StringBuilder x = new StringBuilder(
                String.format(Locale.ROOT, "%s contact %d %d %d", n, c.beginCount, c.endCount, c.hitCount));
        for (b3ContactBeginTouchEvent e : c.beginEvents) {
            x.append(String.format(Locale.ROOT, " b:%d-%d:%d:%d", e.shapeIdA.index1, e.shapeIdB.index1,
                    e.contactId.index1, e.contactId.generation));
        }
        for (b3ContactEndTouchEvent e : c.endEvents) {
            x.append(String.format(Locale.ROOT, " e:%d-%d:%d:%d", e.shapeIdA.index1, e.shapeIdB.index1,
                    e.contactId.index1, e.contactId.generation));
        }
        x.append(String.format(Locale.ROOT, " sensor %d %d", s.beginCount, s.endCount));
        for (b3SensorBeginTouchEvent e : s.beginEvents) {
            x.append(String.format(Locale.ROOT, " b:%d-%d", e.sensorShapeId.index1, e.visitorShapeId.index1));
        }
        for (b3SensorEndTouchEvent e : s.endEvents) {
            x.append(String.format(Locale.ROOT, " e:%d-%d", e.sensorShapeId.index1, e.visitorShapeId.index1));
        }
        b3ShapeId[] ids = new b3ShapeId[8];
        int count = b3Shape_GetSensorData(sensor, ids, 8);
        x.append(String.format(Locale.ROOT, " overlaps %d", count));
        for (int i = 0; i < count; ++i) {
            x.append(String.format(Locale.ROOT, " %d:%d", ids[i].index1, ids[i].generation));
        }
        l.add(x.toString());
    }

    private static String probe() throws Exception {
        Path r = new File(".").getCanonicalFile().toPath();
        Path o = r.resolve("build/parity");
        Path e = o.resolve("box3d_events_probe");
        Files.createDirectories(o);
        List<String> c = new ArrayList<>(
                Arrays.asList("clang", "-std=c17", "-O2", "-ffp-contract=off", "-DBOX3D_DISABLE_SIMD",
                        "-I" + r.resolve("vendor/box3d/include"), "-I" + r.resolve("vendor/box3d/src")));
        try (java.util.stream.Stream<Path> s = Files.list(r.resolve("vendor/box3d/src"))) {
            s.filter((java.nio.file.Path p) -> p.getFileName().toString().endsWith(".c")).sorted()
                    .map(Path::toString)
                    .forEach(c::add);
        }
        c.add(r.resolve("tools/parity/box3d_events_probe.c").toString());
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
