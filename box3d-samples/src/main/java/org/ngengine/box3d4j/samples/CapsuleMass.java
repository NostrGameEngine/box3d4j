package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3ComputeCapsuleMass;
import static org.ngengine.box3d4j.B3.b3ComputeHullMass;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorAqua;
import static org.ngengine.box3d4j.B3.b3_colorBlueViolet;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.List;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct renderer-neutral port of Geometry / Capsule Mass.
 */
public final class CapsuleMass {
    private CapsuleMass() {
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
                SampleControl.decimal("sides", "Sides", () -> (float) state.sides,
                        (Float value) -> state.createCapsuleHull(Math.round(value)), 3.0f,
                        State.MAX_SIDES, 1.0f, 0));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            sink.capsule(b3WorldTransform_identity, state.capsule, b3_colorAqua);
            sink.hull(b3WorldTransform_identity, state.box.base,
                    b3_colorBlueViolet);
            if (state.hull != null) {
                sink.hull(b3WorldTransform_identity,
                        state.hull, b3_colorYellow);
            }
            BoxHullSample.axes(sink);
        };
        return new SampleScene("capsule-mass", world, new b3BodyId(), null,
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
        static final int MAX_SIDES = 6;
        final float radius = 1.0f;
        final float length = 2.0f;
        final b3Capsule capsule = new b3Capsule(
                new b3Vec3(-0.5f * length, 0.0f, 0.0f),
                new b3Vec3(0.5f * length, 0.0f, 0.0f), radius);
        final b3BoxHull box = b3MakeBoxHull(radius + 0.5f * length,
                radius, radius);
        int sides = 6;
        b3HullData hull;

        State() {
            createCapsuleHull(sides);
        }

        void createCapsuleHull(int value) {
            sides = Math.max(3, Math.min(MAX_SIDES, value));
            if (hull != null) {
                b3DestroyHull(hull);
            }
            int count = 2 * sides * sides;
            b3Vec3[] points = new b3Vec3[count];
            float delta = B3_PI / (sides - 1.0f);
            float angle1 = -0.5f * B3_PI;
            int index = 0;
            for (int i = 0; i < sides; ++i) {
                float sin1 = (float) StrictMath.sin(angle1);
                float cos1 = (float) StrictMath.cos(angle1);
                float angle2 = -0.5f * B3_PI;
                for (int j = 0; j < sides; ++j) {
                    points[index++] = new b3Vec3(1.0f + radius * cos1,
                            radius * sin1 * (float) StrictMath.cos(angle2),
                            radius * sin1 * (float) StrictMath.sin(angle2));
                    angle2 += delta;
                }
                angle1 += delta;
            }
            angle1 = 0.5f * B3_PI;
            for (int i = 0; i < sides; ++i) {
                float sin1 = (float) StrictMath.sin(angle1);
                float cos1 = (float) StrictMath.cos(angle1);
                float angle2 = -0.5f * B3_PI;
                for (int j = 0; j < sides; ++j) {
                    points[index++] = new b3Vec3(-1.0f + radius * cos1,
                            radius * sin1 * (float) StrictMath.cos(angle2),
                            radius * sin1 * (float) StrictMath.sin(angle2));
                    angle2 += delta;
                }
                angle1 += delta;
            }
            hull = b3CreateHull(points, count, count);
        }

        b3MassData hullMass() {
            return b3ComputeHullMass(hull, 1.0f);
        }

        b3MassData capsuleMass() {
            return b3ComputeCapsuleMass(capsule, 1.0f);
        }

        b3MassData boxMass() {
            return b3ComputeHullMass(box.base, 1.0f);
        }

        void close() {
            if (hull != null) {
                b3DestroyHull(hull);
            }
        }
    }
}
