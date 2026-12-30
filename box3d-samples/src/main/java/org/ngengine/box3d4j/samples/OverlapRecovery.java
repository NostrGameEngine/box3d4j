package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3World_SetContactTuning;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct recreatable setup and controls port of Robustness / Overlap Recovery.
 */
public final class OverlapRecovery {
    private OverlapRecovery() {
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
        addGround(world, 20.0f);

        int[] baseCount = { 4 };
        float[] overlap = { 0.25f };
        float[] extent = { 0.5f };
        float[] speed = { 3.0f };
        float[] hertz = { 30.0f };
        float[] dampingRatio = { 10.0f };
        b3BodyId[][] bodyIds = { new b3BodyId[0] };
        b3BodyId focus = new b3BodyId();
        Runnable rebuild = () -> bodyIds[0] = createBodies(world, bodyIds[0], focus,
                baseCount[0], overlap[0], extent[0], speed[0], hertz[0], dampingRatio[0]);
        rebuild.run();

        List<SampleControl> controls = List.of(
                SampleControl.decimal("extent", "Extent", () -> extent[0], (Float value) -> {
                    extent[0] = value;
                    rebuild.run();
                }, 0.1f, 1.0f, 0.1f, 1),
                SampleControl.decimal("base-count", "Base Count", () -> (float) baseCount[0],
                        (Float value) -> {
                            baseCount[0] = Math.max(1, Math.min(10, Math.round(value)));
                            rebuild.run();
                        }, 1.0f, 10.0f, 1.0f),
                SampleControl.decimal("overlap", "Overlap", () -> overlap[0], (Float value) -> {
                    overlap[0] = value;
                    rebuild.run();
                }, 0.0f, 1.0f, 0.05f, 2),
                SampleControl.decimal("speed", "Speed", () -> speed[0], (Float value) -> {
                    speed[0] = value;
                    rebuild.run();
                }, 0.0f, 10.0f, 0.5f, 1),
                SampleControl.decimal("hertz", "Hertz", () -> hertz[0], (Float value) -> {
                    hertz[0] = value;
                    rebuild.run();
                }, 0.0f, 240.0f, 10.0f),
                SampleControl.decimal("damping-ratio", "Damping Ratio", () -> dampingRatio[0],
                        (Float value) -> {
                            dampingRatio[0] = value;
                            rebuild.run();
                        }, 0.0f, 20.0f, 0.5f, 1),
                SampleControl.action("reset", "Reset Scene", rebuild));
        return new SampleScene("overlap-recovery", world, focus, null, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3BodyId[] createBodies(b3WorldId world, b3BodyId[] oldBodies,
            b3BodyId focus, int baseCount, float overlap,
            float extent, float speed, float hertz,
            float dampingRatio) {
        for (b3BodyId body : oldBodies) {
            if (body != null && b3Body_IsValid(body)) {
                b3DestroyBody(body);
            }
        }
        b3World_SetContactTuning(world, hertz, dampingRatio, speed);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BoxHull box = b3MakeBoxHull(extent, extent, extent);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;
        b3BodyId[] bodies = new b3BodyId[baseCount * (baseCount + 1) / 2];
        int bodyIndex = 0;
        float fraction = 1.0f - overlap;
        float y = extent;
        for (int i = 0; i < baseCount; ++i) {
            float x = fraction * extent * (i - baseCount);
            for (int j = i; j < baseCount; ++j) {
                bodyDef.position = new b3Pos(x, y, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, box.base);
                bodies[bodyIndex++] = body;
                x += 2.0f * fraction * extent;
            }
            y += 2.0f * fraction * extent;
        }
        copyId(focus, bodies[0]);
        return bodies;
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
