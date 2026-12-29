package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Shapes / High Resistance from {@code sample_shapes.cpp}. */
public final class HighResistance {
    private static final int COUNT = 10;

    private HighResistance() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 50.0f);

        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -1.0f, 0.0f),
            new b3Vec3(0.0f, 1.0f, 0.0f), 0.5f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 30.0f * B3_DEG_TO_RAD);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int index = 0; index < COUNT; ++index) {
            bodyDef.position = new b3Pos(-22.0f + 5.0f * index, 1.5f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef.baseMaterial.rollingResistance = 0.2f * index;
            b3CreateCapsuleShape(body, shapeDef, capsule);
            if (index == 0) focus = body;
        }
        return new SampleScene("high-resistance", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.name = "ground";
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
