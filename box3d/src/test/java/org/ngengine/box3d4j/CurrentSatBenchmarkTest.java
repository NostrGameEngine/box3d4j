package org.ngengine.box3d4j;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.junit.jupiter.api.Test;

/**
 * All nine native hull pairings: 9000 placed transforms/caches and warm/cold bounded/unbounded queries.
 */
final class CurrentSatBenchmarkTest {
    @Test
    void nativePlacementCachesAndAllQueryModesMatch() throws Exception {
        ByteBuffer bytes;
        try (InputStream input = getClass().getResourceAsStream("sat-benchmark.bin.gz")) {
            assertNotNull(input);
            try (GZIPInputStream gzip = new GZIPInputStream(input)) {
                bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            }
        }
        for (int a = 0; a < 3; ++a) {
            for (int b = 0; b < 3; ++b) {
                assertEquals(bytes.getInt(), a);
                assertEquals(bytes.getInt(), b);
                try (SampleSatBenchmark data = new SampleSatBenchmark(a, b)) {
                    scalar(bytes, data.targetDistance);
                    scalar(bytes, data.maxPlacementError);
                    for (int i = 0; i < 1000; ++i) {
                        b3Transform transform = data.transforms[i];
                        vector(bytes, transform.p);
                        vector(bytes, transform.q.v);
                        scalar(bytes, transform.q.s);
                        b3SimplexCache cache = data.cache(i);
                        scalar(bytes, cache.metric);
                        assertEquals(bytes.getInt(), cache.count);
                        for (int value : cache.indexA) {
                            assertEquals(bytes.getInt(), value);
                        }
                        for (int value : cache.indexB) {
                            assertEquals(bytes.getInt(), value);
                        }
                    }
                    for (int sphere = 0; sphere < 2; ++sphere) {
                        data.enableInscribedSphere(sphere != 0);
                        for (int warm = 0; warm < 2; ++warm) {
                            SampleSatBenchmark.Result result = data.run(1, warm != 0);
                            assertEquals(bytes.getInt(), result.queryCount);
                            scalar(bytes, result.averageDistance);
                            scalar(bytes, result.averageSeparation);
                            scalar(bytes, result.averageIterations);
                            assertEquals(bytes.getInt(), result.earlyReturnCount);
                            assertEquals(0, result.earlyReturnCount);
                        }
                    }
                }
            }
        }
        assertFalse(bytes.hasRemaining());
    }

    private static void vector(ByteBuffer b, b3Vec3 v) {
        scalar(b, v.x);
        scalar(b, v.y);
        scalar(b, v.z);
    }

    private static void scalar(ByteBuffer b, float v) {
        assertEquals(b.getInt(), Float.floatToRawIntBits(v));
    }
}
