package org.box3d4j.samples;

import org.box3d4j.*;
import java.util.List;
import static org.box3d4j.B3.*;

/**
 * Cast a box away from a nearby surface using the current encroachment rule.
 */
public final class EncroachCast {
    private EncroachCast() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(def);
        b3WorldId world = b3CreateWorld(def);
        State state = new State();
        state.query();
        List<SampleControl> controls = List.of(
            SampleControl.toggle("encroach", "Can Encroach", () -> state.encroach, v -> state.encroach = v),
            SampleControl.decimal("gap", "Gap (mm)", () -> state.gap, v -> state.gap = v, 0, 20, 0.1f, 1),
            SampleControl.decimal("angle", "Angle", () -> state.angle, v -> state.angle = v, -5, 5, 0.1f, 1),
            SampleControl.decimal("distance", "Distance", () -> state.distance, v -> state.distance = v, 0, 4, 0.1f, 1));
        return new SampleScene("encroach-cast", world, new b3BodyId(), dt -> state.query(), null,
            controls, false, null, state::draw,
            () -> new b3AABB(new b3Vec3(-3, -0.5f, -3), new b3Vec3(5, 2, 3)));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static final class State {
        final b3BoxHull ground = b3MakeTransformedBoxHull(3, 0.25f, 3,
            new b3Transform(new b3Vec3(0, -0.25f, 0), b3Quat_identity));
        final b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        float gap = 4, angle = 0.5f, distance = 2;
        boolean encroach = true;
        b3Transform transform;
        b3Vec3 translation;
        b3CastOutput output;

        void query() {
            transform = new b3Transform(new b3Vec3(0, 0.5f + 0.001f * gap, 0), b3Quat_identity);
            float radians = angle * B3_DEG_TO_RAD;
            translation = new b3Vec3(distance * (float) StrictMath.cos(radians),
                distance * (float) StrictMath.sin(radians), 0);
            b3ShapeCastPairInput input = new b3ShapeCastPairInput();
            input.proxyA = new b3ShapeProxy(ground.boxPoints, ground.base.vertexCount, 0);
            input.proxyB = new b3ShapeProxy(box.boxPoints, box.base.vertexCount, 0);
            input.transform = transform; input.translationB = translation;
            input.maxFraction = 1; input.canEncroach = encroach;
            output = b3ShapeCast(input);
        }

        void draw(SampleOverlay.Sink sink) {
            sink.hull(b3WorldTransform_identity.copy(), ground.base, b3_colorSteelBlue);
            sink.hull(new b3WorldTransform(new b3Pos(transform.p), transform.q), box.base, b3_colorGreen);
            b3Vec3 end = b3MulAdd(transform.p, output.hit ? output.fraction : 1, translation);
            sink.hull(new b3WorldTransform(new b3Pos(end), transform.q), box.base,
                output.hit ? b3_colorRed : b3_colorGray);
            sink.line(new b3Pos(transform.p), new b3Pos(b3Add(transform.p, translation)), b3_colorWhite);
            if (output.hit) {
                sink.point(new b3Pos(output.point), 8, b3_colorRed);
                sink.line(new b3Pos(output.point), new b3Pos(b3MulAdd(output.point, 0.5f, output.normal)), b3_colorYellow);
            }
            sink.text(new b3Pos(0, 2, 0), String.format(java.util.Locale.ROOT,
                "hit = %s, fraction = %.3f, iterations = %d", output.hit, output.fraction, output.iterations), b3_colorWhite);
            sink.text(new b3Pos(0, 1.8f, 0), String.format(java.util.Locale.ROOT,
                "Encroach applies to gaps up to %.2f mm", 1250.0f * B3_LINEAR_SLOP()), b3_colorWhite);
        }
    }
}
