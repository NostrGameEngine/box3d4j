package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Stacking / Box Stack from {@code sample_stacking.cpp}. */
public final class BoxStack {
    private BoxStack() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 40.0f);

        float a = 0.5f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "cube";
        bodyDef.type = b3_dynamicBody;
        b3BoxHull cube = b3MakeBoxHull(a, a, a);
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < 40; ++i) {
            bodyDef.position = new b3Pos(0.0f, 1.5f * a + 2.5f * a * i, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.rollingResistance = 0.1f;
            b3CreateHullShape(body, shapeDef, cube.base);
            if (i == 0) focus = body;
        }
        return new SampleScene("box-stack", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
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
