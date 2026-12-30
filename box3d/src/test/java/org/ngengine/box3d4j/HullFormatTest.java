package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HULL_VERSION;
import static org.ngengine.box3d4j.B3.b3CloneAndTransformHull;
import static org.ngengine.box3d4j.B3.b3CreateComplexHull;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3GetHullEdgeCosines;
import static org.ngengine.box3d4j.B3.b3GetHullSoaNormals;
import static org.ngengine.box3d4j.B3.b3GetHullSoaVertices;
import static org.ngengine.box3d4j.B3.b3IsValidHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3SerializeHull;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

final class HullFormatTest {
    @Test
    void currentNativeBlobsMatchForBoxesTransformsAndGenericHulls() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("hull-format.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        int cases = fixture.getInt();
        assertEquals(20, cases);
        for (int sample = 0; sample < cases; sample++) {
            int kind = fixture.getInt();
            int count = fixture.getInt();
            float[] parameters = new float[count];
            for (int i = 0; i < count; i++) {
                parameters[i] = fixture.getFloat();
            }
            byte[] nativeBlob = new byte[fixture.getInt()];
            fixture.get(nativeBlob);
            b3HullData hull = create(kind, parameters);
            assertNotNull(hull, "fixture hull=" + sample);
            long originalVersion = hull.version;
            long originalHash = hull.hash;
            int originalSize = hull.byteCount;
            try {
                byte[] cleared = nativeBlob.clone();
                Arrays.fill(cleared, 8, 16, (byte) 0);
                assertArrayEquals(cleared, B3HullFormat.write(hull, true), "native layout sample=" + sample);
                assertArrayEquals(nativeBlob, B3HullFormat.write(hull, false),
                        "native hash sample=" + sample);
                ByteBuffer nativeData = ByteBuffer.wrap(nativeBlob).order(ByteOrder.LITTLE_ENDIAN);
                assertEquals(B3_HULL_VERSION, hull.version);
                assertEquals(nativeData.getLong(8), hull.hash);
                assertEquals(nativeBlob.length, hull.byteCount);
                assertEquals(nativeData.getInt(104), hull.vertexOffset);
                assertEquals(nativeData.getInt(108), hull.pointOffset);
                assertEquals(nativeData.getInt(116), hull.edgeOffset);
                assertEquals(nativeData.getInt(124), hull.planeOffset);
                assertEquals(nativeData.getInt(128), hull.faceOffset);
                assertEquals(nativeData.getInt(132), hull.soaVertexOffset);
                assertEquals(nativeData.getInt(136), hull.soaNormalOffset);
                assertEquals(nativeData.getInt(140), hull.edgeCosineOffset);
                assertArrayEquals(nativeBlob, b3SerializeHull(hull, false),
                        "default serializer sample=" + sample);
                assertEquals(originalVersion, hull.version);
                assertEquals(originalHash, hull.hash);
                assertEquals(originalSize, hull.byteCount);
            } finally {
                if (kind >= 2) {
                    b3DestroyHull(hull);
                }
            }
        }
        assertFalse(fixture.hasRemaining());
    }

    @Test
    void publicSoaViewsAndBoxCopiesPreserveNativePaddingAndOwnership() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("hull-format.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        for (int sample = 0, count = fixture.getInt(); sample < count; sample++) {
            fixture.getInt();
            int parameters = fixture.getInt();
            fixture.position(fixture.position() + 4 * parameters);
            byte[] blob = new byte[fixture.getInt()];
            fixture.get(blob);
            b3HullData hull = B3HullFormat.read(blob);
            ByteBuffer nativeData = ByteBuffer.wrap(blob).order(ByteOrder.LITTLE_ENDIAN);
            float[][] views = { b3GetHullSoaVertices(hull), b3GetHullSoaNormals(hull),
                    b3GetHullEdgeCosines(hull) };
            int[] offsets = { hull.soaVertexOffset, hull.soaNormalOffset, hull.edgeCosineOffset };
            int vertexStride = (hull.vertexCount + 7) & ~7;
            int normalStride = (hull.faceCount + 7) & ~7;
            assertEquals(3 * vertexStride, views[0].length);
            assertEquals(3 * normalStride, views[1].length);
            assertEquals(hull.edgeCount / 2, views[2].length);
            for (int view = 0; view < views.length; view++) {
                for (int i = 0; i < views[view].length; i++) {
                    assertEquals(nativeData.getInt(offsets[view] + 4 * i),
                            Float.floatToRawIntBits(views[view][i]),
                            "sample=" + sample + " view=" + view + " index=" + i);
                }
            }
            assertArrayEquals(blob, B3HullFormat.write(hull, false), "loaded SoA round trip");
            b3HullData copy = new b3HullData(hull);
            assertNotSame(hull.vx, copy.vx);
            assertNotSame(hull.nx, copy.nx);
            assertNotSame(hull.edgeCosines, copy.edgeCosines);
            assertArrayEquals(blob, B3HullFormat.write(copy, false), "cloned SoA round trip");
        }
        assertFalse(fixture.hasRemaining());
        b3BoxHull box = b3MakeTransformedBoxHull(1, 2, 3,
                new b3Transform(new b3Vec3(4, 5, 6), b3MakeQuatFromAxisAngle(b3Vec3_axisY, .25f)));
        assertSame(box.base.vx, box.vx);
        assertSame(box.base.vy, box.vy);
        assertSame(box.base.vz, box.vz);
        assertSame(box.base.nx, box.nx);
        assertSame(box.base.ny, box.ny);
        assertSame(box.base.nz, box.nz);
        assertSame(box.base.edgeCosines, box.edgeCosines);
        b3BoxHull copy = new b3BoxHull(box);
        assertSame(copy.base.vx, copy.vx);
        assertSame(copy.base.nx, copy.nx);
        assertSame(copy.base.edgeCosines, copy.edgeCosines);
        assertNotSame(box.vx, copy.vx);
        assertNotSame(box.nx, copy.nx);
        assertArrayEquals(box.vx, copy.vx);
        assertArrayEquals(box.nx, copy.nx);
        assertArrayEquals(box.edgeCosines, copy.edgeCosines);
    }

    @Test
    void complexHullFactoryMatchesNativeRandomSequenceTopologyAndBlob() throws Exception {
        ByteBuffer expected;
        try (InputStream input = getClass().getResourceAsStream("complex-hull.bin")) {
            assertNotNull(input);
            expected = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        for (int i = 0, count = expected.getInt(); i < count; i++) {
            float radius = expected.getFloat();
            byte[] blob = new byte[expected.getInt()];
            expected.get(blob);
            b3HullData hull = b3CreateComplexHull(radius);
            if (blob.length == 0) {
                assertNull(hull);
                continue;
            }
            try {
                assertNotNull(hull);
                assertEquals(B3HullFormat.VERSION, hull.version);
                assertArrayEquals(blob, B3HullFormat.write(hull, false), "complex radius=" + radius);
            } finally {
                b3DestroyHull(hull);
            }
        }
        assertFalse(expected.hasRemaining());
    }

    @Test
    void nativeTopologyLimitsAcceptThe256thHalfEdgeAndRejectLargerHulls() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("hull-limits.bin.gz");
                java.util.zip.GZIPInputStream gzip = new java.util.zip.GZIPInputStream(input)) {
            fixture = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(20, fixture.getInt());
        int accepted = 0;
        int rejected = 0;
        int maxEdges = 0;
        for (int sample = 0; sample < 20; sample++) {
            assertEquals(sample, fixture.getInt());
            int budget = fixture.getInt();
            int count = fixture.getInt();
            b3Vec3[] points = b3Vec3.array(count);
            for (b3Vec3 point : points) {
                point.set(fixture.getFloat(), fixture.getFloat(), fixture.getFloat());
            }
            byte[] expected = new byte[fixture.getInt()];
            fixture.get(expected);
            b3HullData hull = b3CreateHull(points, count, budget);
            if (expected.length == 0) {
                assertNull(hull, "native rejection sample=" + sample);
                rejected++;
                continue;
            }
            assertNotNull(hull, "native acceptance sample=" + sample);
            try {
                assertTrue(b3IsValidHull(hull));
                assertArrayEquals(expected, b3SerializeHull(hull, false), "native hull sample=" + sample);
                maxEdges = Math.max(maxEdges, hull.edgeCount);
                accepted++;
            } finally {
                b3DestroyHull(hull);
            }
        }
        assertFalse(fixture.hasRemaining());
        assertEquals(16, accepted);
        assertEquals(4, rejected);
        assertEquals(256, maxEdges);
    }

    @Test
    void outOfRangeTopologyCannotWrapIntoAValidCurrentBlob() {
        b3HullData hull = b3MakeBoxHull(1, 2, 3).base;
        hull.edges[0].face = 256;
        assertThrows(IllegalArgumentException.class, () -> B3HullFormat.write(hull, false));
    }

    private static b3HullData create(int kind, float[] values) {
        if (kind == 3) {
            b3Vec3[] points = b3Vec3.array(values.length / 3);
            for (int i = 0; i < points.length; i++) {
                points[i].set(values[3 * i], values[3 * i + 1], values[3 * i + 2]);
            }
            return b3CreateHull(points, points.length, points.length);
        }
        if (kind == 0) {
            return b3MakeBoxHull(values[0], values[1], values[2]).base;
        }
        b3Quat rotation = new b3Quat(new b3Vec3(values[6], values[7], values[8]), values[9]);
        b3Transform transform = new b3Transform(new b3Vec3(values[3], values[4], values[5]), rotation);
        if (kind == 1) {
            return b3MakeTransformedBoxHull(values[0], values[1], values[2], transform).base;
        }
        assertEquals(2, kind);
        return b3CloneAndTransformHull(b3MakeBoxHull(values[0], values[1], values[2]).base,
                transform, new b3Vec3(values[10], values[11], values[12]));
    }
}
