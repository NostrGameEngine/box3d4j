package org.ngengine.box3d4j.samples;

import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.zip.GZIPInputStream;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;
import org.junit.jupiter.api.Test;

final class EdgeAxisWedgeSampleBehaviorTest {
    static int record;
    static int angleDifferences;

    static void I(ByteBuffer b, int v, String s) {
        int e = b.getInt();
        if (e != v) {
            throw new AssertionError(record + " " + s + " expected=" + Integer.toHexString(e) + " actual="
                    + Integer.toHexString(v));
        }
    }

    static void F(ByteBuffer b, float v, String s) {
        I(b, Float.floatToRawIntBits(v), s);
    }

    static void V(ByteBuffer b, b3Vec3 v, String s) {
        F(b, v.x, s + "x");
        F(b, v.y, s + "y");
        F(b, v.z, s + "z");
    }

    // The native UI uses acosf; permit its final rounding bit only for displayed degrees.
    static void A(ByteBuffer b, EdgeAxisWedge.Arc a) {
        V(b, a.u, "u");
        V(b, a.v, "v");
        V(b, a.peak, "peak");
        F(b, a.a, "a");
        F(b, a.b, "b");
        F(b, a.c, "c");
        F(b, a.separationU, "sepU");
        F(b, a.separationV, "sepV");
        float e = b.getFloat();
        if (Float.floatToRawIntBits(e) != Float.floatToRawIntBits(a.outsideDegrees)) {
            angleDifferences++;
            if (Math.abs(e - a.outsideDegrees) > 0.0001f) {
                throw new AssertionError(record + " display angle " + e + " vs " + a.outsideDegrees);
            }
        }
        I(b, a.inside ? 1 : 0, "inside");
    }

    @Test
    void nativeSearchesAxesAndNormalWedgesMatch() throws Exception {
        ByteBuffer b;
        try (InputStream resource = getClass()
                .getResourceAsStream("/org/ngengine/box3d4j/edge-axis-wedge.bin.gz");
                GZIPInputStream gzip = new GZIPInputStream(resource)) {
            b = ByteBuffer.wrap(gzip.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
        }
        for (int kind = 0; kind < 3; kind++) {
            try (EdgeAxisWedge.State s = new EdgeAxisWedge.State()) {
                if (kind > 0) {
                    s.setHull(kind);
                }
                for (int phase = 0; phase < 2; phase++) {
                    for (int index = 0; index < (phase == 0 ? 3 : 64); index++) {
                        if (phase == 0 && index > 0) {
                            s.search();
                        }
                        I(b, kind, "kind");
                        I(b, phase, "phase");
                        I(b, index, "index");
                        int count = b.getInt();
                        int found = b.getInt();
                        int wins = b.getInt();
                        int seed = b.getInt();
                        b3WorldTransform pose = new b3WorldTransform(
                                new b3Pos(b.getFloat(), b.getFloat(), b.getFloat()), new b3Quat(
                                        new b3Vec3(b.getFloat(), b.getFloat(), b.getFloat()), b.getFloat()));
                        if (phase == 1) {
                            s.transformB.p = pose.p;
                            s.transformB.q = pose.q;
                            s.compute();
                        } else {
                            if (count != s.searchCount || found != (s.searchFound ? 1 : 0)
                                    || seed != s.seed) {
                                throw new AssertionError(record + " search count " + count + " vs "
                                        + s.searchCount + " seed " + seed + " vs " + s.seed);
                            }
                            for (double[] v : new double[][] { { pose.p.x, s.transformB.p.x },
                                    { pose.p.y, s.transformB.p.y }, { pose.p.z, s.transformB.p.z },
                                    { pose.q.v.x, s.transformB.q.v.x }, { pose.q.v.y, s.transformB.q.v.y },
                                    { pose.q.v.z, s.transformB.q.v.z }, { pose.q.s, s.transformB.q.s } }) {
                                if (Double.doubleToRawLongBits(v[0]) != Double.doubleToRawLongBits(v[1])) {
                                    throw new AssertionError(record + " pose " + v[0] + " vs " + v[1]);
                                }
                            }
                        }
                        if (wins != (s.edgeWins ? 1 : 0)) {
                            throw new AssertionError("wins");
                        }
                        F(b, s.faceA, "faceA");
                        F(b, s.faceB, "faceB");
                        V(b, s.edge.normal, "edge normal");
                        F(b, s.edge.separation, "edge separation");
                        I(b, s.edge.edgeA, "edgeA");
                        I(b, s.edge.edgeB, "edgeB");
                        V(b, s.centerOffset, "center offset");
                        F(b, s.radius, "radius");
                        if (s.edge.edgeA != -1) {
                            A(b, s.arcA);
                            A(b, s.arcB);
                        }
                        record++;
                    }
                }
            }
        }
        if (b.hasRemaining()) {
            throw new AssertionError("trailing " + b.remaining());
        }
        if (record != 201) {
            throw new AssertionError("record count " + record);
        }
    }
}
