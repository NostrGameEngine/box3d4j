package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Stacking / Cylinder from {@code sample_stacking.cpp}. */
public final class Cylinder {
    private Cylinder() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 10.0f);

        b3HullData hull = b3CreateCylinder(1.0f, 0.25f, 0.0f, 12);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "cylinder";
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3();
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = 0.05f;
        b3CreateHullShape(body, shapeDef, hull);
        b3DestroyHull(hull);
        return new SampleScene("cylinder", world, body);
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
