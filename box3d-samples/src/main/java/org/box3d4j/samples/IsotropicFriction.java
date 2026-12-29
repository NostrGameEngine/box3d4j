package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Shapes / Isotropic Friction from {@code sample_shapes.cpp}. */
public final class IsotropicFriction {
    private static final int BOX_COUNT = 32;

    private IsotropicFriction() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 100.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.6f;
        b3HullData box = b3MakeBoxHull(1.0f, 1.0f, 1.0f).base;
        b3BodyId focus = new b3BodyId();
        for (int index = 0; index < BOX_COUNT; ++index) {
            float alpha = B3_PI / 16.0f * index;
            b3CosSin cs = b3ComputeCosSin(alpha);
            bodyDef.position = new b3Pos(15.0f * cs.cosine, 1.0f, 15.0f * cs.sine);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -alpha);
            bodyDef.linearVelocity = new b3Vec3(25.0f * cs.cosine, 0.0f, 25.0f * cs.sine);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, shapeDef, box);
            if (index == 0) focus = body;
        }
        return new SampleScene("isotropic-friction", world, focus);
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
