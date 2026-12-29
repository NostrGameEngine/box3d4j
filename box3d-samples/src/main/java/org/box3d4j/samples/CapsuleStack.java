package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Stacking / Capsule Stack from {@code sample_stacking.cpp}. */
public final class CapsuleStack {
    private CapsuleStack() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 40.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.motionLocks.linearZ = true;
        bodyDef.motionLocks.angularX = true;
        bodyDef.motionLocks.angularY = true;
        bodyDef.motionLocks.angularZ = true;
        float radius = 0.5f;
        b3Capsule capsule = new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f),
            new b3Vec3(1.0f, 0.0f, 0.0f), radius);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        float y = 1.5f * radius;
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < 20; ++i) {
            bodyDef.position = new b3Pos(0.0f, y, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(body, shapeDef, capsule);
            if (i == 0) focus = body;
            y += 2.0f * radius;
        }
        return new SampleScene("capsule-stack", world, focus);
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
