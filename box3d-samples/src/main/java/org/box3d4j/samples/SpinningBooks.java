package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Bodies / Spinning Book from {@code sample_bodies.cpp}. */
public final class SpinningBooks {
    private SpinningBooks() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 10.0f);

        b3BoxHull box = b3MakeBoxHull(0.35f, 0.08f, 0.5f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.gravityScale = 0.0f;
        b3ShapeDef shapeDef = b3DefaultShapeDef();

        bodyDef.position = new b3Pos(-2.0f, 2.0f, 0.0f);
        bodyDef.angularVelocity = new b3Vec3(5.0f, 0.01f, 0.01f);
        b3BodyId first = b3CreateBody(world, bodyDef);
        b3CreateHullShape(first, shapeDef, box.base);

        bodyDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
        bodyDef.angularVelocity = new b3Vec3(0.01f, 5.0f, 0.01f);
        b3BodyId second = b3CreateBody(world, bodyDef);
        b3CreateHullShape(second, shapeDef, box.base);

        bodyDef.position = new b3Pos(2.0f, 2.0f, 0.0f);
        bodyDef.angularVelocity = new b3Vec3(0.01f, 0.01f, -5.0f);
        b3BodyId third = b3CreateBody(world, bodyDef);
        b3CreateHullShape(third, shapeDef, box.base);
        return new SampleScene("spinning-books", world, first);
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
