package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeScaledBoxHull;
import static org.ngengine.box3d4j.B3.b3Mul;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3SafeScale;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.List;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct renderer-neutral port of Geometry / Box Hull.
 */
public final class BoxHullSample {
    private BoxHullSample() {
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
                decimal("hx", "Half width X", () -> state.halfWidths.x,
                        (Float value) -> {
                            state.halfWidths.x = value;
                            state.rebuild();
                        }, 0.1f, 2.0f, 0.1f, 1),
                decimal("hy", "Half width Y", () -> state.halfWidths.y,
                        (Float value) -> {
                            state.halfWidths.y = value;
                            state.rebuild();
                        }, 0.1f, 2.0f, 0.1f, 1),
                decimal("hz", "Half width Z", () -> state.halfWidths.z,
                        (Float value) -> {
                            state.halfWidths.z = value;
                            state.rebuild();
                        }, 0.1f, 2.0f, 0.1f, 1),
                decimal("cx", "Center X", () -> state.transform.p.x,
                        (Float value) -> {
                            state.transform.p.x = value;
                            state.rebuild();
                        }, -2.0f, 2.0f, 0.1f, 1),
                decimal("cy", "Center Y", () -> state.transform.p.y,
                        (Float value) -> {
                            state.transform.p.y = value;
                            state.rebuild();
                        }, -2.0f, 2.0f, 0.1f, 1),
                decimal("cz", "Center Z", () -> state.transform.p.z,
                        (Float value) -> {
                            state.transform.p.z = value;
                            state.rebuild();
                        }, -2.0f, 2.0f, 0.1f, 1),
                decimal("rx", "Rotation X", () -> state.rotation.x,
                        (Float value) -> {
                            state.rotation.x = value;
                            state.updateRotation();
                            state.rebuild();
                        },
                        -180.0f, 180.0f, 5.0f, 0),
                decimal("ry", "Rotation Y", () -> state.rotation.y,
                        (Float value) -> {
                            state.rotation.y = value;
                            state.updateRotation();
                            state.rebuild();
                        },
                        -180.0f, 180.0f, 5.0f, 0),
                decimal("rz", "Rotation Z", () -> state.rotation.z,
                        (Float value) -> {
                            state.rotation.z = value;
                            state.updateRotation();
                            state.rebuild();
                        },
                        -180.0f, 180.0f, 5.0f, 0),
                decimal("sx", "Post scale X", () -> state.postScale.x,
                        (Float value) -> {
                            state.postScale.x = value;
                            state.rebuild();
                        }, -2.0f, 2.0f, 0.1f, 1),
                decimal("sy", "Post scale Y", () -> state.postScale.y,
                        (Float value) -> {
                            state.postScale.y = value;
                            state.rebuild();
                        }, -2.0f, 2.0f, 0.1f, 1),
                decimal("sz", "Post scale Z", () -> state.postScale.z,
                        (Float value) -> {
                            state.postScale.z = value;
                            state.rebuild();
                        }, -2.0f, 2.0f, 0.1f, 1),
                SampleControl.action("refresh", "Refresh", state::rebuild));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            if (state.hull != null) {
                sink.hull(b3WorldTransform_identity,
                        state.hull, b3_colorYellow);
            }
            sink.hull(b3WorldTransform_identity, state.box.base, b3_colorCyan);
            axes(sink);
        };
        return new SampleScene("box-hull", world, new b3BodyId(), null, null,
                controls, false, state::close, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static SampleControl decimal(String id, String label,
            java.util.function.Supplier<Float> value,
            java.util.function.Consumer<Float> setter,
            float min, float max, float step, int decimals) {
        return SampleControl.decimal(id, label, value, setter, min, max, step, decimals);
    }

    static void axes(SampleOverlay.Sink sink) {
        b3Pos origin = new b3Pos();
        sink.line(origin, new b3Pos(1.0f, 0.0f, 0.0f), b3_colorRed);
        sink.line(origin, new b3Pos(0.0f, 1.0f, 0.0f), b3_colorGreen);
        sink.line(origin, new b3Pos(0.0f, 0.0f, 1.0f), b3_colorBlue);
    }

    static final class State {
        final b3Vec3 halfWidths = new b3Vec3(1.0f, 0.5f, 0.25f);
        final b3Vec3 postScale = b3Vec3_one.copy();
        final b3Vec3 rotation = new b3Vec3();
        final b3Transform transform = b3Transform_identity.copy();
        b3BoxHull box;
        b3HullData hull;

        State() {
            updateRotation();
            rebuild();
        }

        void updateRotation() {
            b3Quat qx = b3MakeQuatFromAxisAngle(b3Vec3_axisX,
                    B3_DEG_TO_RAD * rotation.x);
            b3Quat qy = b3MakeQuatFromAxisAngle(b3Vec3_axisY,
                    B3_DEG_TO_RAD * rotation.y);
            b3Quat qz = b3MakeQuatFromAxisAngle(b3Vec3_axisZ,
                    B3_DEG_TO_RAD * rotation.z);
            transform.q = b3MulQuat(qz, b3MulQuat(qy, qx));
        }

        void rebuild() {
            if (hull != null) {
                b3DestroyHull(hull);
            }
            b3Vec3 scale = b3SafeScale(postScale);
            b3Vec3 h = halfWidths;
            hull = b3CreateHull(new b3Vec3[] {
                    point(scale, h.x, h.y, h.z), point(scale, h.x, h.y, -h.z),
                    point(scale, h.x, -h.y, h.z), point(scale, h.x, -h.y, -h.z),
                    point(scale, -h.x, h.y, h.z), point(scale, -h.x, h.y, -h.z),
                    point(scale, -h.x, -h.y, h.z), point(scale, -h.x, -h.y, -h.z)
            }, 8, 8);
            box = b3MakeScaledBoxHull(halfWidths, transform, postScale);
        }

        private b3Vec3 point(b3Vec3 scale, float x, float y, float z) {
            return b3Mul(scale, b3TransformPoint(transform, new b3Vec3(x, y, z)));
        }

        void close() {
            if (hull != null) {
                b3DestroyHull(hull);
            }
        }
    }
}
