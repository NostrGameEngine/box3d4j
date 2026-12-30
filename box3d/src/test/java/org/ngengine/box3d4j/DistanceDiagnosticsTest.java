package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3TimeOfImpact;
import static org.ngengine.box3d4j.B3.b3_toiStateOverlapped;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

final class DistanceDiagnosticsTest {
    @Test
    void initiallyOverlappingSweepsReportTheCommonWorldPoint() {
        b3TOIInput input = new b3TOIInput();
        input.proxyA = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(2, 3, 4) }, 1, 1);
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { new b3Vec3(2, 3, 4) }, 1, 1);
        input.sweepA.c1 = new b3Vec3(100, 200, 300);
        input.sweepA.c2 = input.sweepA.c1.copy();
        input.sweepB = input.sweepA.copy();
        input.maxFraction = 1;
        b3TOIOutput output = b3TimeOfImpact(input);
        assertEquals(b3_toiStateOverlapped, output.state);
        assertEquals(0, output.fraction);
        assertVec(new b3Vec3(102, 203, 304), output.point, 0, "overlap point");
        assertVec(new b3Vec3(), output.normal, 0, "overlap normal");
    }

    @Test
    void nativeWitnessesCountersAndCachesMatchForOverlapAndSeparatedColdAndWarmQueries() throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("distance-diagnostics.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(128, fixture.getInt());
        for (int sample = 0; sample < 128; sample++) {
            assertEquals(sample, fixture.getInt());
            b3DistanceInput input = new b3DistanceInput();
            input.proxyA = proxy(fixture);
            input.proxyB = proxy(fixture);
            input.transform = new b3Transform(vec(fixture),
                    new b3Quat(fixture.getFloat(), fixture.getFloat(), fixture.getFloat(),
                            fixture.getFloat()));
            input.useRadii = fixture.getInt() != 0;
            b3SimplexCache cache = cache(fixture);
            int capacity = fixture.getInt();
            b3DistanceOutput actual = b3ShapeDistance(input, cache,
                    capacity == 0 ? null : new b3Simplex[capacity], capacity);
            assertVec(vec(fixture), actual.pointA, sample, "pointA");
            assertVec(vec(fixture), actual.pointB, sample, "pointB");
            assertVec(vec(fixture), actual.normal, sample, "normal");
            assertFloat(fixture.getFloat(), actual.distance, sample, "distance");
            assertEquals(fixture.getInt(), actual.iterations, "iterations sample=" + sample);
            assertEquals(fixture.getInt(), actual.simplexCount, "simplexCount sample=" + sample);
            b3SimplexCache expected = cache(fixture);
            assertFloat(expected.metric, cache.metric, sample, "cache metric");
            assertEquals(expected.count, cache.count, "cache count sample=" + sample);
            assertArrayEquals(expected.indexA, cache.indexA, "cache A sample=" + sample);
            assertArrayEquals(expected.indexB, cache.indexB, "cache B sample=" + sample);
        }
        assertFalse(fixture.hasRemaining());
    }

    private static b3ShapeProxy proxy(ByteBuffer bytes) {
        int count = bytes.getInt();
        float radius = bytes.getFloat();
        b3Vec3[] points = new b3Vec3[count];
        for (int i = 0; i < count; i++) {
            points[i] = vec(bytes);
        }
        return new b3ShapeProxy(points, count, radius);
    }

    private static b3SimplexCache cache(ByteBuffer bytes) {
        b3SimplexCache cache = new b3SimplexCache();
        cache.metric = bytes.getFloat();
        cache.count = bytes.getInt();
        for (int i = 0; i < 4; i++) {
            cache.indexA[i] = bytes.getInt();
            cache.indexB[i] = bytes.getInt();
        }
        return cache;
    }

    private static b3Vec3 vec(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, int sample, String field) {
        assertFloat(expected.x, actual.x, sample, field + ".x");
        assertFloat(expected.y, actual.y, sample, field + ".y");
        assertFloat(expected.z, actual.z, sample, field + ".z");
    }

    private static void assertFloat(float expected, float actual, int sample, String field) {
        assertEquals(Float.floatToRawIntBits(expected), Float.floatToRawIntBits(actual),
                field + " sample=" + sample);
    }
}
