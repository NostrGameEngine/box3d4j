package org.ngengine.box3d4j.samples;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.ngengine.box3d4j.B3;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.junit.jupiter.api.Test;

final class HullCullingSampleBehaviorTest {
    static int n;

    static void I(ByteBuffer b, int v, String s) {
        int e = b.getInt();
        if (e != v) {
            throw new AssertionError(n + " " + s + " expected=" + Integer.toHexString(e) + " actual="
                    + Integer.toHexString(v));
        }
    }

    static void F(ByteBuffer b, float v, String s) {
        I(b, Float.floatToRawIntBits(v), s);
    }

    @Test
    void nativeFeatureStatesAndBoundsMatchForAllModes() throws Exception {
        ByteBuffer bytes;
        try (InputStream resource = getClass()
                .getResourceAsStream("/org/ngengine/box3d4j/hull-culling.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(resource)) {
            bytes = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        for (int kind = 0; kind < 3; kind++) {
            try (HullCulling.State state = new HullCulling.State()) {
                if (!B3.b3IsValidQuat(state.transformA.q)) {
                    throw new AssertionError("invalid identity transform");
                }
                if (kind > 0) {
                    state.cylinders = true;
                    state.sides = kind == 1 ? 3 : 32;
                    state.rebuild();
                }
                for (int pose = 0; pose < 64; pose++) {
                    for (int mode = 0; mode < 4; mode++) {
                        I(bytes, kind, "kind");
                        I(bytes, pose, "pose");
                        I(bytes, mode, "mode");
                        b3Transform t = new b3Transform(
                                new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat()),
                                new b3Quat(new b3Vec3(bytes.getFloat(), bytes.getFloat(), bytes.getFloat()),
                                        bytes.getFloat()));
                        state.bound = mode;
                        state.culling(t);
                        for (int v : new int[] { state.seedA, state.seedB, state.probeA, state.probeB,
                                state.keptA, state.keptB, state.sphereKeptA, state.sphereKeptB,
                                state.separatedFeature, state.probeApplied ? 1 : 0 }) {
                            I(bytes, v, "counts");
                        }
                        F(bytes, state.separationA, "separationA");
                        F(bytes, state.separationB, "separationB");
                        F(bytes, state.gap, "gap");
                        for (int[] a : new int[][] { state.faceA, state.faceB, state.edgeA, state.edgeB }) {
                            I(bytes, a.length, "length");
                        }
                        for (int[] a : new int[][] { state.faceA, state.faceB, state.edgeA, state.edgeB }) {
                            for (int v : a) {
                                I(bytes, v, "feature state");
                            }
                        }
                        n++;
                    }
                }
            }
        }
        if (bytes.hasRemaining()) {
            throw new AssertionError("trailing");
        }
        if (n != 768) {
            throw new AssertionError("case count " + n);
        }
    }
}
