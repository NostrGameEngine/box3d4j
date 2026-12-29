package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Stacking / Cylinder Stack from {@code sample_stacking.cpp}. */
public final class CylinderStack {
    private CylinderStack() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 10.0f);

        b3HullData hull = b3CreateCylinder(1.0f, 0.5f, 0.0f, 15);
        b3Vec3[] scales = {
            b3Vec3_one,
            new b3Vec3(-0.75f, 1.0f, 1.0f),
            new b3Vec3(1.2f, 1.0f, -0.9f),
            new b3Vec3(0.9f, 0.9f, 0.9f)
        };
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < 10; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "cylinder";
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 1.1f * i, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateTransformedHullShape(body, b3DefaultShapeDef(), hull,
                b3Transform_identity, scales[i % scales.length]);
            if (i == 0) focus = body;
        }
        b3DestroyHull(hull);
        return new SampleScene("cylinder-stack", world, focus);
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
