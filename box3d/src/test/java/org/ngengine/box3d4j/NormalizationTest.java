package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3GetLengthAndNormalize;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;

final class NormalizationTest {
    @Test
    void nativeLengthAndNormalizationMatchAcrossAllFloatExponentsAndTheSmallVectorBoundary()
            throws Exception {
        ByteBuffer fixture;
        try (InputStream input = getClass().getResourceAsStream("normalization.bin")) {
            assertNotNull(input);
            fixture = ByteBuffer.wrap(input.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        assertEquals(1140, fixture.getInt());
        for (int sample = 0; sample < 1140; sample++) {
            b3Vec3 value = vec(fixture);
            float expectedLength = fixture.getFloat();
            b3Vec3 expected = vec(fixture);
            float[] length = { -1 };
            b3Vec3 actual = b3GetLengthAndNormalize(length, value);
            assertFloat(expectedLength, length[0], sample);
            assertVec(expected, actual, sample);
            assertVec(expected, b3Normalize(value), sample);
        }
        assertFalse(fixture.hasRemaining());
    }

    private static b3Vec3 vec(ByteBuffer bytes) {
        return new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat());
    }

    private static void assertVec(b3Vec3 expected, b3Vec3 actual, int sample) {
        assertFloat(expected.x, actual.x, sample);
        assertFloat(expected.y, actual.y, sample);
        assertFloat(expected.z, actual.z, sample);
    }

    private static void assertFloat(float expected, float actual, int sample) {
        assertEquals(Float.floatToRawIntBits(expected), Float.floatToRawIntBits(actual), "sample=" + sample);
    }
}
