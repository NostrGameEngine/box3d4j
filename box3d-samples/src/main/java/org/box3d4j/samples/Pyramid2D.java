package org.box3d4j.samples;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3_dynamicBody;

import org.box3d4j.b3BodyDef;
import org.box3d4j.b3BodyId;
import org.box3d4j.b3BoxHull;
import org.box3d4j.b3Pos;
import org.box3d4j.b3ShapeDef;
import org.box3d4j.b3WorldDef;
import org.box3d4j.b3WorldId;

/**
 * Direct setup port of Stacking / Pyramid2D from {@code sample_stacking.cpp}.
 */
public final class Pyramid2D {
    private static final int SIZE = 12;

    private Pyramid2D() {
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
        addGround(world, 40.0f);

        float a = 1.0f;
        b3BoxHull box = b3MakeBoxHull(a, a, a);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.motionLocks.linearZ = true;
        bodyDef.motionLocks.angularX = true;
        bodyDef.motionLocks.angularY = true;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int row = 0; row < SIZE; ++row) {
            for (int column = 0; column < SIZE - row; ++column) {
                bodyDef.position = new b3Pos((-10.0f + 2.0f * column + row) * a,
                        (1.5f + 2.5f * row) * a, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, box.base);
                if (row == 0 && column == 0) {
                    focus = body;
                }
            }
        }
        return new SampleScene("pyramid2d", world, focus);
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
