package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Pos_zero;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct renderer-neutral port of Issues / Hull Crash.
 */
public final class IssueHullCrash {
    private IssueHullCrash() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        b3Vec3[] source = {
                new b3Vec3(100.000000f, -142.292389f, 130.826111f),
                new b3Vec3(99.5354385f, -71.3011093f, 130.826111f),
                new b3Vec3(99.5930862f, -80.1112213f, -100.000000f),
                new b3Vec3(100.000000f, -142.292389f, -100.000000f),
                new b3Vec3(99.5930862f, -80.1112213f, 130.826111f)
        };
        b3Vec3[] points = new b3Vec3[source.length];
        for (int i = 0; i < source.length; ++i) {
            points[i] = b3MulSV(0.01f, source[i]);
        }
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            if (hull != null) {
                sink.hull(new b3WorldTransform(b3Pos_zero, b3Quat_identity), hull,
                        b3_colorYellow);
            } else {
                for (b3Vec3 point : points) {
                    sink.point(new b3Pos(point), 5.0f,
                            b3_colorWhite);
                }
            }
            sink.line(new b3Pos(), new b3Pos(1.0f, 0.0f, 0.0f), b3_colorRed);
            sink.line(new b3Pos(), new b3Pos(0.0f, 1.0f, 0.0f), b3_colorGreen);
            sink.line(new b3Pos(), new b3Pos(0.0f, 0.0f, 1.0f), b3_colorBlue);
        };
        return new SampleScene("issue-hull-crash", world, new b3BodyId(), null,
                null, java.util.List.of(), false,
                () -> {
                    if (hull != null) {
                        b3DestroyHull(hull);
                    }
                }, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
