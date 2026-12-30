package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3ClampInt;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3Hull2D;
import static org.ngengine.box3d4j.B3.b3SimplifyHull2D;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Point2D;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Interactive native hull welding and area-based simplification diagnostics.
 */
public final class Hull2D {
    private Hull2D() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        b3WorldId world = b3CreateWorld(def);
        State state = new State();
        state.generate();
        state.query();
        List<SampleControl> controls = List.of(
                SampleControl.choice("source", "Source", new String[] { "Random", "Circle", "Sliver" },
                        () -> state.source, (int v) -> {
                            state.source = v;
                            state.generate();
                        }),
                SampleControl.decimal("points", "Point Count", () -> (float) state.pointCount,
                        (Float v) -> {
                            state.pointCount = (int) (float) v;
                            state.generate();
                        }, 4, 64, 1),
                SampleControl.action("regenerate", "Regenerate", state::generate),
                SampleControl.decimal("target", "Target Count", () -> (float) state.target,
                        (Float v) -> state.target = (int) (float) v, 3, 64, 1),
                SampleControl.toggle("labels", "Draw Labels", () -> state.labels,
                        (Boolean v) -> state.labels = v));
        return new SampleScene("hull-2d", world, new b3BodyId(), (float dt) -> state.query(), null, controls,
                false, null, state::draw, () -> new b3AABB(new b3Vec3(-6, -6, 0), new b3Vec3(6, 6, 0.1f)));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        final SampleRandom random = new SampleRandom(12345);
        b3Point2D[] input;
        b3Point2D[] hull;
        b3Point2D[] simplified;
        int source;
        int pointCount = 20;
        int target = 6;
        int hullCount;
        int simplifiedCount;
        float scale;
        boolean labels = true;

        void generate() {
            scale = source == 2 ? 50 : 1;
            input = new b3Point2D[source == 2 ? 5 : pointCount];
            float[][] sliver = { { 0, 0 }, { -0.00305632968f, 0.0000554900616f },
                    { -0.00305632968f, 0.0246563386f }, { -0.00305632968f, 0.0246562902f },
                    { -0.00305632968f, 0.0800221488f } };
            float delta = 2.0f * B3_PI / input.length;
            for (int i = 0; i < input.length; ++i) {
                b3Point2D p = new b3Point2D();
                p.originalIndex = i;
                if (source == 0) {
                    p.p = new b3Vec2(random.range(-5, 5), random.range(-5, 5));
                } else if (source == 1) {
                    float angle = delta * i;
                    p.p = new b3Vec2(5 * (float) StrictMath.cos(angle), 5 * (float) StrictMath.sin(angle));
                } else {
                    p.p = new b3Vec2(sliver[i][0], sliver[i][1]);
                }
                input[i] = p;
            }
            target = b3ClampInt(target, 3, input.length);
        }

        void query() {
            target = b3ClampInt(target, 3, input.length);
            b3Point2D[] scratch = new b3Point2D[input.length];
            for (int i = 0; i < input.length; ++i) {
                scratch[i] = input[i].copy();
            }
            hull = new b3Point2D[2 * input.length];
            hullCount = b3Hull2D(scratch, scratch.length, hull);
            simplified = new b3Point2D[2 * input.length];
            for (int i = 0; i < hullCount; ++i) {
                simplified[i] = hull[i].copy();
            }
            simplifiedCount = b3SimplifyHull2D(simplified, hullCount, target);
        }

        b3Pos position(b3Vec2 p, float z) {
            return new b3Pos(scale * p.x, scale * p.y, z);
        }

        void draw(SampleOverlay.Sink sink) {
            sink.text(new b3Pos(-5, 5.5f, 0), "input = " + input.length + ", hull = " + hullCount
                    + ", simplified = " + simplifiedCount, b3_colorWhite);
            boolean[] onHull = new boolean[input.length];
            for (int i = 0; i < hullCount; ++i) {
                onHull[hull[i].originalIndex] = true;
            }
            for (int i = 0; i < input.length; ++i) {
                if (!onHull[i]) {
                    sink.point(position(input[i].p, 0), 4, b3_colorGray);
                    if (labels) {
                        sink.text(position(input[i].p, 0), Integer.toString(i), b3_colorGray);
                    }
                }
            }
            polygon(sink, hull, hullCount, 0, 6, b3_colorCyan, labels);
            polygon(sink, simplified, simplifiedCount, 0.01f, 10, b3_colorYellow, false);
        }

        void polygon(SampleOverlay.Sink sink, b3Point2D[] points, int count, float z,
                float size, int color, boolean showLabels) {
            for (int i = 0; i < count; ++i) {
                b3Pos p = position(points[i].p, z);
                sink.line(p, position(points[(i + 1) % count].p, z), color);
                sink.point(p, size, color);
                if (showLabels) {
                    sink.text(p, Integer.toString(points[i].originalIndex), color);
                }
            }
        }
    }
}
