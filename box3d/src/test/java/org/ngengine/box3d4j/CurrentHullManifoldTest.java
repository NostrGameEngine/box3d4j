package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CollideHulls;
import static org.ngengine.box3d4j.B3.b3MakeFeatureId;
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

final class CurrentHullManifoldTest {
    @Test
    void currentGeometryDispatchMatchesNativeContactsAndCachedFeatures() throws Exception {
        verify(fixture(), false);
    }

    @Test
    void workersAndRetainedResultsOwnTheirClippingStorage() throws Exception {
        byte[] fixture = fixture();
        ExecutorService workers = Executors.newFixedThreadPool(4);
        try {
            List<Future<?>> futures = new ArrayList<>();
            for (int worker = 0; worker < 4; worker++) {
                futures.add(workers.submit(() -> verify(fixture, true)));
            }
            for (Future<?> future : futures) {
                future.get();
            }
        } finally {
            workers.shutdownNow();
        }
    }

    private static void verify(byte[] fixture, boolean direct) {
        ByteBuffer bytes = ByteBuffer.wrap(fixture).order(ByteOrder.LITTLE_ENDIAN);
        b3HullData[] hulls = new b3HullData[bytes.getInt()];
        assertEquals(12, hulls.length);
        for (int i = 0; i < hulls.length; i++) {
            byte[] blob = new byte[bytes.getInt()];
            bytes.get(blob);
            hulls[i] = B3HullFormat.read(blob);
        }
        assertEquals(512, bytes.getInt());
        int totalPoints = 0;
        int cacheHits = 0;
        b3LocalManifold retained = null;
        int[] retainedBits = null;
        for (int sample = 0; sample < 512; sample++) {
            int a = bytes.getInt();
            int b = bytes.getInt();
            b3SATCache cache = new b3SATCache();
            cache.type = bytes.getInt();
            for (int pass = 0; pass < 4; pass++) {
                b3Transform transform = new b3Transform(vector(bytes),
                        new b3Quat(vector(bytes), bytes.getFloat()));
                b3LocalManifold manifold = new b3LocalManifold(4);
                if (direct) {
                    B3ConvexManifold.collideCurrentHulls(manifold, 4, hulls[a], hulls[b], transform, cache);
                } else {
                    b3CollideHulls(manifold, 4, hulls[a], hulls[b], transform, cache);
                }
                if (retained != null) {
                    assertArrayEquals(retainedBits, bits(retained),
                            "a later query changed a retained result");
                }
                assertVector(bytes, manifold.normal, sample, pass, "normal");
                assertEquals(bytes.getInt(), manifold.pointCount,
                        "point count, sample=" + sample + " pass=" + pass);
                totalPoints += manifold.pointCount;
                for (int point = 0; point < manifold.pointCount; point++) {
                    b3LocalManifoldPoint actual = manifold.points[point];
                    assertVector(bytes, actual.point, sample, pass, "point " + point);
                    assertFloat(bytes, actual.separation, sample, pass, "separation " + point);
                    assertEquals(bytes.getInt(), b3MakeFeatureId(actual.pair), "feature pair");
                }
                assertFloat(bytes, cache.separation, sample, pass, "cache separation");
                assertEquals(bytes.getInt(), cache.type, "cache type");
                assertEquals(bytes.getInt(), cache.indexA, "cache index A");
                assertEquals(bytes.getInt(), cache.indexB, "cache index B");
                assertEquals(bytes.getInt(), cache.hit, "cache hit");
                cacheHits += cache.hit;
                retained = manifold;
                retainedBits = bits(manifold);
            }
        }
        assertFalse(bytes.hasRemaining());
        assertEquals(4685, totalPoints);
        assertEquals(1416, cacheHits);
    }

    private static int[] bits(b3LocalManifold manifold) {
        int[] result = new int[4 + 5 * manifold.pointCount];
        result[0] = Float.floatToRawIntBits(manifold.normal.x);
        result[1] = Float.floatToRawIntBits(manifold.normal.y);
        result[2] = Float.floatToRawIntBits(manifold.normal.z);
        result[3] = manifold.pointCount;
        for (int i = 0; i < manifold.pointCount; i++) {
            b3LocalManifoldPoint point = manifold.points[i];
            result[4 + 5 * i] = Float.floatToRawIntBits(point.point.x);
            result[5 + 5 * i] = Float.floatToRawIntBits(point.point.y);
            result[6 + 5 * i] = Float.floatToRawIntBits(point.point.z);
            result[7 + 5 * i] = Float.floatToRawIntBits(point.separation);
            result[8 + 5 * i] = b3MakeFeatureId(point.pair);
        }
        return result;
    }

    private static void assertVector(ByteBuffer bytes, b3Vec3 value, int sample, int pass, String field) {
        assertFloat(bytes, value.x, sample, pass, field + ".x");
        assertFloat(bytes, value.y, sample, pass, field + ".y");
        assertFloat(bytes, value.z, sample, pass, field + ".z");
    }

    private static void assertFloat(ByteBuffer bytes, float actual, int sample, int pass, String field) {
        int expected = bytes.getInt();
        int value = Float.floatToRawIntBits(actual);
        if (expected != value) {
            fail("sample=" + sample + " pass=" + pass + " field=" + field
                    + " expected=" + Integer.toHexString(expected) + " actual=" + Integer.toHexString(value));
        }
    }

    private static byte[] fixture() throws Exception {
        try (InputStream input = CurrentHullManifoldTest.class
                .getResourceAsStream("hull-manifold.bin.gz")) {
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
