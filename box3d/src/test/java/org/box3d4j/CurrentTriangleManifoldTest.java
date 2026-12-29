package org.box3d4j;

import static org.box3d4j.B3.b3CollideTriangleAndCapsule;
import static org.box3d4j.B3.b3CollideTriangleAndHull;
import static org.box3d4j.B3.b3CollideTriangleAndSphere;
import static org.box3d4j.B3.b3MakeCubeHull;
import static org.box3d4j.B3.b3MakeFeatureId;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

final class CurrentTriangleManifoldTest {
    @Test
    void meshRestOffsetAppliesOnlyToTheNewTriangleOverload() {
        b3Vec3 a = new b3Vec3(-3, -1.002f, -3);
        b3Vec3 b = new b3Vec3(0, -1.002f, 3);
        b3Vec3 c = new b3Vec3(3, -1.002f, -3);
        b3HullData hull = b3MakeCubeHull(1.0f).base;
        b3LocalManifold manifold = new b3LocalManifold(8);
        b3CollideTriangleAndHull(manifold, 8, a, b, c, 0, hull, new b3SATCache(), false);
        assertEquals(0, manifold.pointCount);
        b3CollideTriangleAndHull(manifold, 8, a, b, c, hull, new b3SATCache(), false);
        assertEquals(6, manifold.pointCount);
        assertEquals(1.002f - 1.0f, manifold.points[0].separation);
    }

    @Test
    void nativeTriangleApisMatchClippingFeaturesAndWarmCaches() throws Exception {
        verify(fixture());
    }

    @Test
    void concurrentTriangleQueriesKeepTheirOutputsAndCachesIndependent() throws Exception {
        byte[] fixture = fixture();
        ExecutorService workers = Executors.newFixedThreadPool(4);
        try {
            List<Future<?>> futures = new ArrayList<>();
            for (int i = 0; i < 4; i++) {
                futures.add(workers.submit(() -> verify(fixture)));
            }
            for (Future<?> future : futures) {
                future.get();
            }
        } finally {
            workers.shutdownNow();
        }
    }

    private static void verify(byte[] fixture) {
        ByteBuffer bytes = ByteBuffer.wrap(fixture).order(ByteOrder.LITTLE_ENDIAN);
        b3HullData[] hulls = new b3HullData[bytes.getInt()];
        assertEquals(12, hulls.length);
        for (int i = 0; i < hulls.length; i++) {
            byte[] blob = new byte[bytes.getInt()];
            bytes.get(blob);
            hulls[i] = B3HullFormat.read(blob);
        }
        assertEquals(1024, bytes.getInt());
        int totalPoints = 0;
        b3LocalManifold retained = null;
        int[] retainedBits = null;
        for (int sample = 0; sample < 1024; sample++) {
            int hull = bytes.getInt();
            int flags = bytes.getInt();
            int initialAxis = bytes.getInt();
            boolean speculative = bytes.getInt() != 0;
            b3Sphere sphere = new b3Sphere(vector(bytes), bytes.getFloat());
            b3Capsule capsule = new b3Capsule(vector(bytes), vector(bytes), bytes.getFloat());
            b3SimplexCache gjk = new b3SimplexCache();
            b3SATCache sat = new b3SATCache();
            sat.type = initialAxis;
            for (int pass = 0; pass < 4; pass++) {
                b3Vec3[] triangle = { vector(bytes), vector(bytes), vector(bytes) };
                b3LocalManifold sphereResult = new b3LocalManifold(4);
                b3CollideTriangleAndSphere(sphereResult, 4, triangle, sphere);
                if (retained != null) {
                    assertArrayEquals(retainedBits, bits(retained));
                }
                totalPoints += assertManifold(bytes, sphereResult, sample, pass, "sphere");
                int[] sphereBits = bits(sphereResult);
                b3LocalManifold capsuleResult = new b3LocalManifold(4);
                b3CollideTriangleAndCapsule(capsuleResult, 4, triangle, capsule, gjk);
                assertArrayEquals(sphereBits, bits(sphereResult));
                totalPoints += assertManifold(bytes, capsuleResult, sample, pass, "capsule");
                assertEquals(bytes.getInt(), gjk.count, "GJK count");
                for (int i = 0; i < 3; i++) {
                    assertEquals(bytes.getInt(), gjk.indexA[i], "GJK index A");
                }
                for (int i = 0; i < 3; i++) {
                    assertEquals(bytes.getInt(), gjk.indexB[i], "GJK index B");
                }
                int[] capsuleBits = bits(capsuleResult);
                b3LocalManifold hullResult = new b3LocalManifold(4);
                b3CollideTriangleAndHull(hullResult, 4, triangle[0], triangle[1], triangle[2], flags,
                        hulls[hull], sat, speculative);
                assertArrayEquals(capsuleBits, bits(capsuleResult));
                totalPoints += assertManifold(bytes, hullResult, sample, pass, "hull");
                int[] cache = { Float.floatToRawIntBits(sat.separation), sat.type, sat.indexA, sat.indexB,
                        sat.hit };
                for (int actual : cache) {
                    assertEquals(bytes.getInt(), actual, "SAT cache, sample=" + sample + " pass=" + pass);
                }
                retained = hullResult;
                retainedBits = bits(hullResult);
            }
        }
        assertFalse(bytes.hasRemaining());
        assertEquals(10211, totalPoints);
    }

    private static int assertManifold(ByteBuffer bytes, b3LocalManifold manifold, int sample, int pass,
            String kind) {
        int[] actual = bits(manifold);
        for (int field = 0; field < actual.length; field++) {
            int expected = bytes.getInt();
            if (expected != actual[field]) {
                fail(kind + " sample=" + sample + " pass=" + pass + " field=" + field
                        + " expected=" + Integer.toHexString(expected) + " actual="
                        + Integer.toHexString(actual[field]));
            }
        }
        return manifold.pointCount;
    }

    private static int[] bits(b3LocalManifold m) {
        int[] result = new int[14 + 6 * m.pointCount];
        result[0] = Float.floatToRawIntBits(m.normal.x);
        result[1] = Float.floatToRawIntBits(m.normal.y);
        result[2] = Float.floatToRawIntBits(m.normal.z);
        result[3] = Float.floatToRawIntBits(m.triangleNormal.x);
        result[4] = Float.floatToRawIntBits(m.triangleNormal.y);
        result[5] = Float.floatToRawIntBits(m.triangleNormal.z);
        result[6] = m.pointCount;
        result[7] = m.triangleIndex;
        result[8] = m.i1;
        result[9] = m.i2;
        result[10] = m.i3;
        result[11] = Float.floatToRawIntBits(m.squaredDistance);
        result[12] = m.feature;
        result[13] = m.triangleFlags;
        for (int i = 0; i < m.pointCount; i++) {
            b3LocalManifoldPoint point = m.points[i];
            int start = 14 + 6 * i;
            result[start] = Float.floatToRawIntBits(point.point.x);
            result[start + 1] = Float.floatToRawIntBits(point.point.y);
            result[start + 2] = Float.floatToRawIntBits(point.point.z);
            result[start + 3] = Float.floatToRawIntBits(point.separation);
            result[start + 4] = b3MakeFeatureId(point.pair);
            result[start + 5] = point.triangleIndex;
        }
        return result;
    }

    private static byte[] fixture() throws Exception {
        try (InputStream input = CurrentTriangleManifoldTest.class
                .getResourceAsStream("triangle-manifold-f36d061.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                return gzip.readAllBytes();
            }
        }
    }

    private static b3Vec3 vector(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }
}
