package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Robustness / HighMassRatio1 from {@code sample_robustness.cpp}.
 */
public final class HighMassRatio1 {
    private HighMassRatio1() {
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
        addGround(world, 50.0f);
        float extent = 1.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BoxHull box = b3MakeBoxHull(extent, extent, extent);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int j = 0; j < 3; ++j) {
            int count = 10;
            float offset = -20.0f * extent + 2.0f * (count + 1.0f) * extent * j;
            float y = extent;
            while (count > 0) {
                for (int i = 0; i < count; ++i) {
                    float coefficient = i - 0.5f * count;
                    float yy = count == 1 ? y + 2.0f : y;
                    bodyDef.position = new b3Pos(2.0f * coefficient * extent + offset, yy, 0.0f);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    shapeDef.density = count == 1 ? (j + 1.0f) * 100.0f : 1.0f;
                    b3CreateHullShape(body, shapeDef, box.base);
                    if (j == 0 && count == 10 && i == 0) {
                        focus = body;
                    }
                }
                --count;
                y += 2.0f * extent;
            }
        }
        return new SampleScene("high-mass-ratio-1", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
