package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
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
 * Direct setup port of Stacking / Card House from {@code sample_stacking.cpp}.
 */
public final class CardHouse {
    private CardHouse() {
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

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.7f;
        float cardHeight = 0.2f;
        float cardThickness = 0.001f;
        float cardDepth = 0.1f;
        float angle0 = 25.0f * B3_PI / 180.0f;
        float angle1 = -25.0f * B3_PI / 180.0f;
        float angle2 = 0.5f * B3_PI;
        b3BoxHull cardBox = b3MakeBoxHull(cardThickness, cardHeight, cardDepth);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BodyId focus = null;

        int count = 5;
        float z0 = 0.0f;
        float y = cardHeight - 0.02f;
        while (count != 0) {
            float z = z0;
            for (int i = 0; i < count; ++i) {
                if (i != count - 1) {
                    bodyDef.position = new b3Pos(z + 0.25f, y + cardHeight - 0.015f, 0.0f);
                    bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle2);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, shapeDef, cardBox.base);
                    if (focus == null) {
                        focus = body;
                    }
                }

                bodyDef.position = new b3Pos(z, y, 0.0f);
                bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle1);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, cardBox.base);
                if (focus == null) {
                    focus = body;
                }
                z += 0.175f;

                bodyDef.position = new b3Pos(z, y, 0.0f);
                bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle0);
                body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, cardBox.base);
                z += 0.175f;
            }
            y += cardHeight * 2.0f - 0.03f;
            z0 += 0.175f;
            --count;
        }
        return new SampleScene("card-house", world, focus);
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
