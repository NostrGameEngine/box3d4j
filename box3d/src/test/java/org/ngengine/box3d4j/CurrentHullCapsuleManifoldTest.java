package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3CollideHullAndCapsule;
import static org.ngengine.box3d4j.B3.b3MakeFeatureId;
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

final class CurrentHullCapsuleManifoldTest {
    @Test
    void currentGeometryDispatchMatchesNativePointsAndWarmGjkCaches() throws Exception {
        verify(fixture(), false);
    }

    @Test
    void currentBodyPathMatchesNativeAcrossFourWorkers() throws Exception {
        byte[] fixture = fixture();
        ExecutorService workers = Executors.newFixedThreadPool(4);
        try {
            List<Future<?>> futures = new ArrayList<>();
            for (int i = 0; i < 4; i++) {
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
        assertEquals(1024, bytes.getInt());
        int totalPoints = 0;
        for (int sample = 0; sample < 1024; sample++) {
            int hull = bytes.getInt();
            b3Capsule capsule = new b3Capsule(vector(bytes), vector(bytes), bytes.getFloat());
            b3SimplexCache cache = new b3SimplexCache();
            for (int pass = 0; pass < 4; pass++) {
                b3Transform transform = new b3Transform(vector(bytes),
                        new b3Quat(vector(bytes), bytes.getFloat()));
                b3LocalManifold manifold = new b3LocalManifold(4);
                if (direct) {
                    B3ConvexManifold.collideCurrentHullAndCapsule(manifold, 4, hulls[hull], capsule,
                            transform, cache);
                } else {
                    b3CollideHullAndCapsule(manifold, 4, hulls[hull], capsule, transform, cache);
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
                assertEquals(bytes.getInt(), cache.count, "GJK count");
                for (int i = 0; i < 3; i++) {
                    assertEquals(bytes.getInt(), cache.indexA[i], "GJK index A");
                }
                for (int i = 0; i < 3; i++) {
                    assertEquals(bytes.getInt(), cache.indexB[i], "GJK index B");
                }
            }
        }
        assertFalse(bytes.hasRemaining());
        assertEquals(3804, totalPoints);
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
        try (InputStream input = CurrentHullCapsuleManifoldTest.class
                .getResourceAsStream("hull-capsule.bin.gz")) {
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
