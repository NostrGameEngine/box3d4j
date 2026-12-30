package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;

import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Shared renderer-neutral ports of the sample host's diagnostic primitives.
 */
final class SampleOverlaySupport {
    private SampleOverlaySupport() {
    }

    static SampleOverlay axes(b3WorldTransform transform, float length) {
        return (SampleOverlay.Sink sink) -> drawAxes(sink, transform, length);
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
