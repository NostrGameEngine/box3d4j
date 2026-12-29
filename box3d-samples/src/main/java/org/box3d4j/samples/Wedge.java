package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Stacking / Wedge from {@code sample_stacking.cpp}. */
public final class Wedge {
    private Wedge() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 20.0f);

        b3Vec3[] vertices = {
            new b3Vec3(-1.0f, 1.0f, -0.1f), new b3Vec3(1.0f, 1.0f, -0.1f),
            new b3Vec3(-1.0f, 1.0f, 0.1f), new b3Vec3(1.0f, 1.0f, 0.1f),
            new b3Vec3(-0.5f, 0.5f, 0.0f), new b3Vec3(0.5f, 0.5f, 0.0f)
        };
        b3HullData hull = b3CreateHull(vertices, vertices.length, vertices.length);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 1.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), hull);
        b3DestroyHull(hull);
        return new SampleScene("wedge", world, body);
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
