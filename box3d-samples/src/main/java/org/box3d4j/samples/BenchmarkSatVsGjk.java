package org.box3d4j.samples;

import org.box3d4j.*;
import java.util.List;
import static org.box3d4j.B3.*;

/**
 * Measures native SAT and GJK query workloads on identically placed near-contact hull pairs.
 */
public final class BenchmarkSatVsGjk {
    private BenchmarkSatVsGjk() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef(); if (hooks != null) hooks.applyTo(def);
        b3WorldId world = b3CreateWorld(def);
        State state;
        try { state = new State(); } catch (RuntimeException | Error failure) { b3DestroyWorld(world); throw failure; }
        String[] types = { "Complex", "Rock", "Cylinder" };
        List<SampleControl> controls = List.of(
            SampleControl.choice("hull-a", "Hull A", types, () -> state.typeA, v -> { state.typeA = v; state.rebuild(); }),
            SampleControl.choice("hull-b", "Hull B", types, () -> state.typeB, v -> { state.typeB = v; state.rebuild(); }),
            SampleControl.toggle("sphere", "Inscribed Sphere", () -> state.sphere,
                v -> { state.sphere = v; state.resetAverage = true; }),
            SampleControl.toggle("warm", "Warm Start GJK", () -> state.warm,
                v -> { state.warm = v; state.resetAverage = true; }),
            SampleControl.decimal("pair", "Pair", () -> (float) state.pair, v -> state.pair = (int) (float) v, 0, 999, 1));
        return new SampleScene("sat-vs-gjk", world, new b3BodyId(), dt -> state.step(), null, controls,
            false, state::close, state::draw,
            () -> new b3AABB(new b3Vec3(-2, -2, -2), new b3Vec3(2, 2, 2)));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static final class State {
        SampleSatBenchmark data;
        SampleSatBenchmark.Result result;
        int typeA, typeB, pair;
        boolean sphere = true, warm, resetAverage = true;
        double distanceMicros, satMicros;
        State() { rebuild(); }
        void rebuild() {
            if (data != null) data.close();
            data = new SampleSatBenchmark(typeA, typeB); resetAverage = true; result = null;
        }
        void step() {
            data.enableInscribedSphere(sphere); result = data.run(10, warm);
            if (resetAverage) { distanceMicros = result.distanceMicros; satMicros = result.satMicros; resetAverage = false; }
            else { distanceMicros += 0.05 * (result.distanceMicros - distanceMicros); satMicros += 0.05 * (result.satMicros - satMicros); }
        }
        void draw(SampleOverlay.Sink sink) {
            b3WorldTransform identity = b3WorldTransform_identity.copy();
            b3Transform t = data.transforms[pair];
            sink.hull(identity, data.hullA, b3_colorGreen);
            sink.hull(new b3WorldTransform(new b3Pos(t.p), t.q), data.hullB, b3_colorCyan);
            b3DistanceOutput d = data.distance(pair);
            sink.point(new b3Pos(d.pointA), 8, b3_colorRed);
            sink.point(new b3Pos(d.pointB), 8, b3_colorYellow);
            sink.line(new b3Pos(d.pointA), new b3Pos(d.pointB), b3_colorWhite);
            if (result == null) return;
            sink.text(new b3Pos(-2, 2, 0), String.format(java.util.Locale.ROOT,
                "1000 pairs; %d queries per frame\nGJK %.3f us; SAT %.3f us\nIterations %.2f; target %.4f"
                    + "\nDistance %.4f; separation %.4f\nEarly returns %d",
                result.queryCount, distanceMicros, satMicros, result.averageIterations,
                data.targetDistance, result.averageDistance, result.averageSeparation,
                result.earlyReturnCount), b3_colorWhite, 0.1f);
        }
        void close() { data.close(); }
    }
}
