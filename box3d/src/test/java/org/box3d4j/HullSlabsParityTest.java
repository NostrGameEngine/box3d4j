package org.box3d4j;

import static org.box3d4j.B3.B3_LINEAR_SLOP;
import static org.box3d4j.B3.B3_MAX_HULL_VERTICES;
import static org.box3d4j.B3.b3CreateHull;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

final class HullSlabsParityTest {
    private int state;

    private float sample() {
        state = state * 1664525 + 1013904223;
        return (state >>> 8) / 16777216.0f;
    }

    @Test
    void compareRejectedSlabsAndSurvivingHullHashes() throws IOException {
        List<String> expected = Files.readAllLines(Path.of("tools/parity/box3d_hull_slabs_804557e.txt"));
        float[] widths = { 2e-5f, 4e-5f, 8e-5f, 1e-4f, 1.5e-4f, 2e-4f, 3e-4f, 1e-3f, 5e-3f, 0.05f, 0.2f, 1 };
        b3Vec3[] points = b3Vec3.array(400);
        int row = 0;
        for (int i = 0; i < widths.length; ++i) {
            int count = widths[i] < 0.01f ? 400 : 40;
            for (int seed = 1; seed <= 40; ++seed) {
                state = seed;
                for (int j = 0; j < count; ++j) {
                    points[j].x = sample() * 10 - 5;
                    points[j].y = (sample() - 0.5f) * widths[i];
                    points[j].z = sample() * 10 - 5;
                }
                b3HullData hull = b3CreateHull(points, count, B3_MAX_HULL_VERTICES);
                String actual = String.format(Locale.ROOT, "%d %d %016x", i, seed,
                        hull == null ? 0 : hull.hash);
                assertEquals(expected.get(row++), actual);
            }
        }
        assertEquals(expected.size(), row);
    }

    @Test
    void minimumWidthUsesLinearSlopOnSmallHulls() {
        assertNull(B3.b3CreateComplexHull(0.001f, true));
        assertNotNull(B3.b3CreateComplexHull(0.001f));
        b3Vec3[] points = b3Vec3.array(8);
        for (float scale : new float[] { 0.4f, 0.6f }) {
            float h = scale * B3_LINEAR_SLOP();
            for (int i = 0; i < points.length; ++i) {
                points[i].set((i & 1) - 0.5f, i < 4 ? -h : h, ((i >>> 1) & 1) - 0.5f);
            }
            b3HullData hull = b3CreateHull(points, points.length, points.length);
            if (scale < 0.5f) {
                assertNull(hull);
            } else {
                assertNotNull(hull);
            }
        }
    }
}
