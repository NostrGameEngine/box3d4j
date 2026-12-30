package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Clamp;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.List;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct renderer-neutral port of Geometry / Hull Reduction.
 */
public final class HullReduction {
    private HullReduction() {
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
        State state = new State();
        List<SampleControl> controls = List.of(
                SampleControl.choice("type", "Type", new String[] { "Box", "Sphere" },
                        () -> state.type, state::setType),
                SampleControl.decimal("count", "Vertex limit", () -> (float) state.count,
                        (Float value) -> state.setCount(Math.round(value)), 4.0f, State.CAPACITY,
                        1.0f, 0));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            if (state.hull != null) {
                sink.hull(b3WorldTransform_identity,
                        state.hull, b3_colorYellow);
            }
            BoxHullSample.axes(sink);
        };
        return new SampleScene("hull-reduction", world, new b3BodyId(), null,
                null, controls, false, state::close, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    static final class State {
        static final int CAPACITY = 128;
        static final int BOX = 0;
        static final int SPHERE = 1;
        final b3Vec3[] points = new b3Vec3[CAPACITY];
        int type = SPHERE;
        int count = 16;
        b3HullData hull;

        State() {
            generatePoints();
            generateHull();
        }

        void setType(int value) {
            type = value == BOX ? BOX : SPHERE;
            generatePoints();
            generateHull();
        }

        void setCount(int value) {
            count = Math.max(4, Math.min(CAPACITY, value));
            generateHull();
        }

        void generatePoints() {
            SampleRandom random = new SampleRandom(42);
            if (type == BOX) {
                b3Vec3 lower = new b3Vec3(-2.0f, -2.0f, -2.0f);
                b3Vec3 upper = new b3Vec3(2.0f, 2.0f, 2.0f);
                b3Vec3 boxLower = new b3Vec3(-1.0f, -1.0f, -1.0f);
                b3Vec3 boxUpper = new b3Vec3(1.0f, 1.0f, 1.0f);
                b3Vec3 noiseLower = new b3Vec3(-0.001f, -0.001f, -0.001f);
                b3Vec3 noiseUpper = new b3Vec3(0.001f, 0.001f, 0.001f);
                for (int i = 0; i < points.length; ++i) {
                    b3Vec3 p = b3Clamp(random.vector(lower, upper),
                            boxLower, boxUpper);
                    points[i] = b3Add(p, random.vector(noiseLower, noiseUpper));
                }
            } else {
                for (int i = 0; i < points.length; ++i) {
                    points[i] = random.unitVector();
                }
            }
        }

        void generateHull() {
            if (hull != null) {
                b3DestroyHull(hull);
            }
            hull = b3CreateHull(points, points.length, count);
        }

        void close() {
            if (hull != null) {
                b3DestroyHull(hull);
            }
        }
    }
}
