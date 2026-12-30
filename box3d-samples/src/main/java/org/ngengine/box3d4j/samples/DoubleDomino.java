package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulse;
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
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Stacking / Double Domino from {@code sample_stacking.cpp}.
 */
public final class DoubleDomino {
    private DoubleDomino() {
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

        b3BoxHull box = b3MakeBoxHull(0.125f, 0.5f, 0.25f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.6f;
        shapeDef.density = 4.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        int count = 15;
        float x = -0.5f * count;
        b3BodyId focus = null;
        for (int i = 0; i < count; ++i) {
            bodyDef.position = new b3Pos(x, 0.5f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, shapeDef, box.base);
            if (i == 0) {
                focus = body;
                b3Body_ApplyLinearImpulse(body, new b3Vec3(0.2f, 0.0f, 0.0f),
                        new b3Pos(x, 1.0f, 0.0f), true);
            }
            x += 1.01f;
        }
        return new SampleScene("double-domino", world, focus);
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
