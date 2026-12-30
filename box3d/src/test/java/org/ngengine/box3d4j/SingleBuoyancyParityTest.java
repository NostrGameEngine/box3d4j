package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.Iterator;
import org.ngengine.box3d4j.samples.SampleResult;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SingleBuoyancy;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Compares vertical motion on horizontal and tilted water surfaces against Box3D.
 */
final class SingleBuoyancyParityTest {
    @Test
    void boxSphereAndCapsuleMatchNativeMotion(@TempDir Path directory) throws Exception {
        Iterator<String> rows = nativeMotion(directory, "--sample");
        try (SampleScene scene = SingleBuoyancy.createScene()) {
            for (int type = 0; type < 3; type++) {
                if (type > 0) {
                    scene.controls().get(0).adjust(1);
                }
                assertEquals(-1.0f, scene.result().position.y);
                for (int step = 0; step < 600; step++) {
                    scene.step();
                    SampleResult actual = scene.result();
                    String[] expected = rows.next().split(" ");
                    String context = "shape=" + type + " step=" + step;
                    assertEquals(Double.parseDouble(expected[0]), actual.position.y, context);
                    assertEquals(Float.parseFloat(expected[1]), actual.velocity.y, context);
                }
            }
        }
        assertFalse(rows.hasNext());
    }

    @Test
    void sphereOnTiltedWaterMatchesNativeMotion(@TempDir Path directory) throws Exception {
        Iterator<String> rows = nativeMotion(directory, "--tilted");
        b3WorldId world = B3.b3CreateWorld(B3.b3DefaultWorldDef());
        try {
            b3BodyDef def = B3.b3DefaultBodyDef();
            def.type = B3.b3_dynamicBody;
            if (B3.b3IsDoublePrecision()) {
                def.position = new b3Pos(10000000.125, -10000000.25, 10000000.375);
            }
            b3BodyId body = B3.b3CreateBody(world, def);
            b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.75f);
            b3ShapeId shape = B3.b3CreateSphereShape(body, B3.b3DefaultShapeDef(), sphere);
            b3Vec3 normal = new b3Vec3(0.6f, 0.8f, 0);
            // The plane passes close to the sphere despite its distant reference point.
            b3Pos water = B3.b3OffsetPos(def.position, new b3Vec3(4000.125f, -3000, 0));
            B3.b3World_Step(world, 1.0f / 60.0f, 4);
            for (int step = 0; step < 120; step++) {
                B3.b3Shape_ApplyBuoyancy(shape, normal, water, 2, B3.b3Vec3_zero, 1, 1, true);
                B3.b3World_Step(world, 1.0f / 60.0f, 4);
                String[] expected = rows.next().split(" ");
                String context = "step=" + step;
                assertEquals(Double.parseDouble(expected[0]), B3.b3Body_GetPosition(body).y, context);
                assertEquals(Float.parseFloat(expected[1]), B3.b3Body_GetLinearVelocity(body).y, context);
            }
            assertFalse(rows.hasNext());
        } finally {
            B3.b3DestroyWorld(world);
        }
    }

    private static Iterator<String> nativeMotion(Path directory, String mode) throws Exception {
        Path executable = directory.resolve("single_buoyancy");
        NativeProbe.compile(Path.of("").toRealPath(), "box3d_single_buoyancy_probe.c", executable);
        Process process = new ProcessBuilder(executable.toString(), mode).redirectErrorStream(true).start();
        String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.US_ASCII);
        assertEquals(0, process.waitFor(), output);
        return output.lines().iterator();
    }
}
