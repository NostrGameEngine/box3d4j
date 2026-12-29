package org.box3d4j.samples;

import org.box3d4j.b3Pos;
import org.box3d4j.b3Vec3;
import org.box3d4j.b3WorldTransform;

import static org.box3d4j.B3.*;

/** Shared renderer-neutral ports of the sample host's diagnostic primitives. */
final class SampleOverlaySupport {
    private SampleOverlaySupport() { }

    static SampleOverlay axes(b3WorldTransform transform, float length) {
        return sink -> drawAxes(sink, transform, length);
    }

    static void drawAxes(SampleOverlay.Sink sink, b3WorldTransform transform, float length) {
        b3Pos origin = transform.p;
        sink.line(origin, b3OffsetPos(origin,
            b3RotateVector(transform.q, new b3Vec3(length, 0.0f, 0.0f))), b3_colorRed);
        sink.line(origin, b3OffsetPos(origin,
            b3RotateVector(transform.q, new b3Vec3(0.0f, length, 0.0f))), b3_colorGreen);
        sink.line(origin, b3OffsetPos(origin,
            b3RotateVector(transform.q, new b3Vec3(0.0f, 0.0f, length))), b3_colorBlue);
    }
}
