package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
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

final class HullSeparatingAxisTest {
    @Test
    void nativeAxesSupportIndicesAndEarlyExitsMatchExactly() throws Exception {
        verify(fixture());
    }

    @Test
    void concurrentQueriesOwnTheirResultAndWorkingStorage() throws Exception {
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
        B3HullSAT.Query query = new B3HullSAT.Query();
        int faceA = 0;
        int faceB = 0;
        int edge = 0;
        int separated = 0;
        for (int sample = 0; sample < 1024; sample++) {
            int a = bytes.getInt();
            int b = bytes.getInt();
            b3Transform transform = new b3Transform(vector(bytes),
                    new b3Quat(vector(bytes), bytes.getFloat()));
            for (int early = 0; early < 2; early++) {
                B3HullSAT.compute(query, hulls[a], hulls[b], transform, early != 0);
                assertAxis(bytes, query.faceA, sample, early, "face A");
                assertAxis(bytes, query.faceB, sample, early, "face B");
                assertAxis(bytes, query.edge, sample, early, "edge pair");
                assertEquals(bytes.getInt(), query.separatedFeature, "separated feature " + sample);
                if (query.faceA.indexA != B3_NULL_INDEX) {
                    faceA++;
                }
                if (query.faceB.indexB != B3_NULL_INDEX) {
                    faceB++;
                }
                if (query.edge.indexA != B3_NULL_INDEX) {
                    edge++;
                }
                if (query.separatedFeature != b3_invalidAxis) {
                    separated++;
                }
            }
        }
        assertFalse(bytes.hasRemaining());
        assertTrue(faceA > 1000 && faceB > 1000 && edge > 100 && separated > 10);
    }

    private static void assertAxis(ByteBuffer bytes, B3HullSAT.Axis axis, int sample, int early,
            String label) {
        float[] values = { axis.normal.x, axis.normal.y, axis.normal.z, axis.separation };
        for (int field = 0; field < values.length; field++) {
            int expected = bytes.getInt();
            int actual = Float.floatToRawIntBits(values[field]);
            if (expected != actual) {
                fail("sample=" + sample + " early=" + early + " " + label + " field=" + field
                        + " expected=" + Integer.toHexString(expected) + " actual="
                        + Integer.toHexString(actual));
            }
        }
        assertEquals(bytes.getInt(), axis.indexA, "index A " + sample);
        assertEquals(bytes.getInt(), axis.indexB, "index B " + sample);
        assertEquals(bytes.getInt(), axis.type, "axis type " + sample);
    }

    private static byte[] fixture() throws Exception {
        try (InputStream input = HullSeparatingAxisTest.class
                .getResourceAsStream("hull-sat.bin.gz")) {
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
