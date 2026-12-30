package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CollideTriangleAndHull;
import static org.ngengine.box3d4j.B3.b3Hull2D;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;

/**
 * Compares hull vertices, contact points and separating axes with Box3D 804557e.
 */
final class UpstreamGeometryParityTest {
    private static final Path REFERENCE = Path.of("tools/parity/box3d_geometry_804557e.txt");

    @Test
    void allHullFlagsMatchCollinearAndPolygonInputs() throws IOException {
        List<String> rows = new ArrayList<>();
        for (int count : new int[] { 5, 10 }) {
            for (int flags = 0; flags < 8; ++flags) {
                b3Point2D[] points = {
                        point(2, 0, 0, 6), point(1, 0, 0, 4), point(0, 0, -0.02f, 9), point(0, 0, 0, 1),
                        point(0.0005f, 0, 0, 2), point(2, 1, 0, 0), point(0, 1, 0, 7), point(1, 0.5f, 0, 3),
                        point(1, 1, 0, 8), point(2, 0, -0.001f, 5)
                };
                b3Point2D[] hull = new b3Point2D[2 * count];
                int size = b3Hull2D(points, count, hull, flags);
                StringBuilder row = new StringBuilder("hull " + count + " " + flags + " " + size);
                for (int i = 0; i < size; ++i) {
                    row.append(' ').append(hull[i].originalIndex);
                    append(row, hull[i].p.x);
                    append(row, hull[i].p.y);
                    append(row, hull[i].separation);
                }
                rows.add(row.toString());
            }
        }
        assertEquals(Files.readAllLines(REFERENCE).subList(0, 16), rows);
    }

    private static b3Point2D point(float x, float y, float separation, int index) {
        b3Point2D point = new b3Point2D();
        point.p.set(x, y);
        point.separation = separation;
        point.originalIndex = index;
        return point;
    }

    @Test
    void triangleRestOffsetCrossingAndCachedContactsMatchNativeBits() throws IOException {
        List<String> rows = new ArrayList<>();
        float[] heights = { -0.8f, -1.002f, -1.012f, -1.012f, -1.2f, 0.8f };
        for (int i = 0; i < heights.length; ++i) {
            float y = heights[i];
            triangle(rows, i, new b3Vec3(-3, y, -3), new b3Vec3(0, y, 3), new b3Vec3(3, y, -3), i == 3);
        }
        triangle(rows, 6, new b3Vec3(-0.1875f, 1.59375f, -1.71875f),
                new b3Vec3(-1.46875f, -0.34375f, 1.5625f), new b3Vec3(-1.125f, -0.90625f, 1.6875f), true);
        List<String> expected = Files.readAllLines(REFERENCE);
        assertEquals(expected.subList(16, expected.size()), rows);
    }

    private static void triangle(List<String> rows, int sample, b3Vec3 a, b3Vec3 b, b3Vec3 c,
            boolean speculative) {
        b3HullData hull = b3MakeCubeHull(1.0f).base;
        b3SATCache cache = new b3SATCache();
        for (int pass = 0; pass < 2; ++pass) {
            b3LocalManifold manifold = new b3LocalManifold(8);
            b3CollideTriangleAndHull(manifold, 8, a, b, c, hull, cache, speculative);
            StringBuilder row = new StringBuilder("triangle " + sample + " " + pass);
            row.append(' ').append(manifold.pointCount).append(' ').append(manifold.feature);
            row.append(' ').append(cache.type).append(' ').append(cache.indexA);
            row.append(' ').append(cache.indexB).append(' ').append(cache.hit);
            append(row, cache.separation);
            append(row, manifold.normal);
            for (int j = 0; j < manifold.pointCount; ++j) {
                b3LocalManifoldPoint point = manifold.points[j];
                append(row, point.point);
                append(row, point.separation);
                b3FeaturePair pair = point.pair;
                row.append(' ').append(pair.owner1).append(' ').append(pair.index1);
                row.append(' ').append(pair.owner2).append(' ').append(pair.index2);
            }
            rows.add(row.toString());
        }
    }

    private static void append(StringBuilder row, b3Vec3 vector) {
        append(row, vector.x);
        append(row, vector.y);
        append(row, vector.z);
    }

    private static void append(StringBuilder row, float value) {
        row.append(String.format(Locale.ROOT, " %08x", Float.floatToRawIntBits(value)));
    }
}
