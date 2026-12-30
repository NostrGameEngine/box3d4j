package org.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.Iterator;
import org.box3d4j.samples.SampleResult;
import org.box3d4j.samples.SampleScene;
import org.box3d4j.samples.SingleBuoyancy;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Compares ten seconds of vertical motion per shape, including changes in a running world.
 */
final class SingleBuoyancyParityTest {
    @Test
    void boxSphereAndCapsuleMatchNativeMotion(@TempDir Path directory) throws Exception {
        Path executable = directory.resolve("single_buoyancy");
        NativeProbe.compile(Path.of("").toRealPath(), "box3d_single_buoyancy_probe.c", executable);
        Process process = new ProcessBuilder(executable.toString()).redirectErrorStream(true).start();
        String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.US_ASCII);
        assertEquals(0, process.waitFor(), output);
        Iterator<String> rows = output.lines().iterator();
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
}
