package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct renderer-neutral port of Geometry / Hull Transform. */
public final class HullTransformSample {
    private HullTransformSample() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State();
        List<SampleControl> controls = List.of(
            slider("sx", "Scale X", () -> state.scale.x,
                value -> { state.scale.x = value; state.updateHull(); }, -2.0f, 2.0f, 0.1f, 1),
            slider("sy", "Scale Y", () -> state.scale.y,
                value -> { state.scale.y = value; state.updateHull(); }, -2.0f, 2.0f, 0.1f, 1),
            slider("sz", "Scale Z", () -> state.scale.z,
                value -> { state.scale.z = value; state.updateHull(); }, -2.0f, 2.0f, 0.1f, 1),
            slider("rx", "Rotation X", () -> state.angles.x,
                value -> { state.angles.x = value; state.updateHull(); }, -180.0f, 180.0f, 5.0f, 0),
            slider("ry", "Rotation Y", () -> state.angles.y,
                value -> { state.angles.y = value; state.updateHull(); }, -180.0f, 180.0f, 5.0f, 0),
            slider("rz", "Rotation Z", () -> state.angles.z,
                value -> { state.angles.z = value; state.updateHull(); }, -180.0f, 180.0f, 5.0f, 0),
            slider("px", "Offset X", () -> state.offset.x,
                value -> { state.offset.x = value; state.updateHull(); }, -1.0f, 1.0f, 0.1f, 1),
            slider("py", "Offset Y", () -> state.offset.y,
                value -> { state.offset.y = value; state.updateHull(); }, -1.0f, 1.0f, 0.1f, 1),
            slider("pz", "Offset Z", () -> state.offset.z,
                value -> { state.offset.z = value; state.updateHull(); }, -1.0f, 1.0f, 0.1f, 1)
        );
        SampleOverlay overlay = sink -> {
            sink.hull(new b3WorldTransform(new b3Pos(-2.0f, 0.0f, 0.0f),
                b3Quat_identity), state.original, b3_colorGreen);
            if (state.hull != null) sink.hull(new b3WorldTransform(
                new b3Pos(2.0f, 0.0f, 0.0f), b3Quat_identity), state.hull,
                b3_colorYellow);
            BoxHullSample.axes(sink);
        };
        return new SampleScene("hull-transform", world, new b3BodyId(), null,
            null, controls, false, state::close, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static SampleControl slider(String id, String label,
                                        java.util.function.Supplier<Float> value,
                                        java.util.function.Consumer<Float> setter,
                                        float min, float max, float step, int decimals) {
        return SampleControl.decimal(id, label, value, setter, min, max, step, decimals);
    }

    static final class State {
        final b3HullData original = b3CreateCylinder(1.0f, 0.5f, 0.0f, 9);
        final b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        final b3Vec3 scale = b3Vec3_one.copy();
        final b3Vec3 angles = new b3Vec3();
        final b3Vec3 offset = new b3Vec3();
        b3HullData hull = b3CloneAndTransformHull(original,
            b3Transform_identity, scale);

        void updateHull() {
            if (hull != null) b3DestroyHull(hull);
            b3Quat qx = b3MakeQuatFromAxisAngle(b3Vec3_axisX,
                angles.x * B3_PI / 180.0f);
            b3Quat qy = b3MakeQuatFromAxisAngle(b3Vec3_axisY,
                angles.y * B3_PI / 180.0f);
            b3Quat qz = b3MakeQuatFromAxisAngle(b3Vec3_axisZ,
                angles.z * B3_PI / 180.0f);
            b3Quat rotation = b3MulQuat(qz, b3MulQuat(qy, qx));
            hull = b3CloneAndTransformHull(original,
                new b3Transform(offset, rotation), scale);
        }

        void close() {
            b3DestroyHull(original);
            if (hull != null) b3DestroyHull(hull);
        }
    }
}
