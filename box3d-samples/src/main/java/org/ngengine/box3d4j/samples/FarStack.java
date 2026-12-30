package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3IsDoublePrecision;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of World / Far Stack.
 */
public final class FarStack {
    static final float MAX_OFFSET_KILOMETERS = 10000.0f;
    private static final int COLUMN_COUNT = 6;

    private FarStack() {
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
        State state = new State(world, debugHooks);
        state.offsetKilometers = b3IsDoublePrecision() ? MAX_OFFSET_KILOMETERS : 0.0f;
        state.buildScene();
        List<SampleControl> controls = List.of(
                SampleControl.action("origin", "origin", () -> state.rebuild(0.0f)),
                SampleControl.action("10km", "10km", () -> state.rebuild(10.0f)),
                SampleControl.action("100km", "100km", () -> state.rebuild(100.0f)),
                SampleControl.action("1000km", "1000km", () -> state.rebuild(1000.0f)),
                SampleControl.action("10000km", "10000km",
                        () -> state.rebuild(MAX_OFFSET_KILOMETERS)));
        return new SampleScene("far-stack", world, state.topBody, null, null, controls);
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
        final b3WorldId world;
        final WorldDebugHooks debugHooks;
        final b3BodyId topBody = new b3BodyId();
        float offsetKilometers;
        b3Pos base = new b3Pos();

        State(b3WorldId world, WorldDebugHooks debugHooks) {
            this.world = world;
            this.debugHooks = debugHooks;
        }

        void buildScene() {
            base = new b3Pos(1000.0f * offsetKilometers, 0.0f, 0.0f);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "ground";
            bodyDef.position = offset(base, 0.0f, -1.0f, 0.0f);
            b3BodyId ground = b3CreateBody(world, bodyDef);

            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateHullShape(ground, shapeDef, b3MakeBoxHull(12.0f, 1.0f, 12.0f).base);

            b3HullData box = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
            b3BodyDef boxDef = b3DefaultBodyDef();
            boxDef.type = b3_dynamicBody;
            b3ShapeDef boxShape = b3DefaultShapeDef();
            clear(topBody);
            for (int i = 0; i < COLUMN_COUNT; ++i) {
                float skew = 0.02f * ((i & 1) != 0 ? 1.0f : -1.0f);
                boxDef.position = offset(base, skew, 0.5f + i, 0.0f);
                b3BodyId body = b3CreateBody(world, boxDef);
                b3CreateHullShape(body, boxShape, box);
                copy(topBody, body);
            }
        }

        void rebuild(float offsetKilometers) {
            this.offsetKilometers = offsetKilometers;
            b3DestroyWorld(world);
            b3WorldDef worldDef = b3DefaultWorldDef();
            if (debugHooks != null) {
                debugHooks.applyTo(worldDef);
            }
            copy(world, b3CreateWorld(worldDef));
            buildScene();
        }
    }

    private static b3Pos offset(b3Pos base, float x, float y, float z) {
        return new b3Pos(base.x + x, base.y + y, base.z + z);
    }

    private static void copy(b3WorldId target, b3WorldId source) {
        target.index1 = source.index1;
        target.generation = source.generation;
    }

    private static void copy(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static void clear(b3BodyId id) {
        id.index1 = 0;
        id.world0 = 0;
        id.generation = 0;
    }
}
