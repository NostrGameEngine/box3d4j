package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Cos;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Sin;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Stacking / Card House Thick from {@code sample_stacking.cpp}.
 */
public final class CardHouseThick {
    private CardHouseThick() {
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
        addGround(world, 10.0f);

        float alpha = 25.0f * B3_DEG_TO_RAD;
        float width = 0.38f;
        float height = 0.98f;
        float depth = 0.08f;
        float offsetX = 0.5f * height * b3Sin(alpha) + 0.045f;
        float offsetY = 0.5f * height * b3Cos(alpha) + 0.035f;
        b3BoxHull box = b3MakeBoxHull(0.5f * depth, 0.5f * height, 0.5f * width);
        b3BodyId[] focus = { null };

        addVerticalRow(world, 4, -6.0f * offsetX, offsetX, offsetY, alpha, box, focus);
        addHorizontalRow(world, 3, -4.0f * offsetX, 4.0f * offsetX,
                2.0f * offsetY + 0.04f, box, focus);
        addVerticalRow(world, 3, -4.0f * offsetX, offsetX,
                3.0f * offsetY + 0.08f, alpha, box, focus);
        addHorizontalRow(world, 2, -2.0f * offsetX, 4.0f * offsetX,
                4.0f * offsetY + 0.12f, box, focus);
        addVerticalRow(world, 2, -2.0f * offsetX, offsetX,
                5.0f * offsetY + 0.16f, alpha, box, focus);
        addHorizontalRow(world, 1, -0.0f * offsetX, 4.0f * offsetX,
                6.0f * offsetY + 0.20f, box, focus);
        addVerticalRow(world, 1, -0.0f * offsetX, offsetX,
                7.0f * offsetY + 0.24f, alpha, box, focus);

        return new SampleScene("card-house-thick", world, focus[0]);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addVerticalRow(b3WorldId world, int count, float startX, float offsetX,
            float startY, float alpha, b3BoxHull box,
            b3BodyId[] focus) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.8f;
        for (int index = 0; index < count; ++index) {
            bodyDef.position = new b3Pos(startX - offsetX, startY, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -alpha);
            b3BodyId body1 = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body1, shapeDef, box.base);
            if (focus[0] == null) {
                focus[0] = body1;
            }

            bodyDef.position = new b3Pos(startX + offsetX, startY, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, alpha);
            b3BodyId body2 = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body2, shapeDef, box.base);
            startX += 4.0f * offsetX;
        }
    }

    private static void addHorizontalRow(b3WorldId world, int count, float startX,
            float offsetX, float startY, b3BoxHull box,
            b3BodyId[] focus) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.8f;
        for (int index = 0; index < count; ++index) {
            bodyDef.position = new b3Pos(startX + index * offsetX, startY, 0.0f);
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, shapeDef, box.base);
            if (focus[0] == null) {
                focus[0] = body;
            }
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
