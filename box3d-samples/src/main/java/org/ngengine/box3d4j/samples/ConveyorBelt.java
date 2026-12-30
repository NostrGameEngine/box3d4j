package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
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
 * Direct setup port of Shapes / Conveyor Belt.
 */
public final class ConveyorBelt {
    private ConveyorBelt() {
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
        b3BodyDef platformDef = b3DefaultBodyDef();
        platformDef.position = new b3Pos(-5.0f, 5.0f, 0.0f);
        platformDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.2f);
        b3BodyId platform = b3CreateBody(world, platformDef);
        b3ShapeDef platformShape = b3DefaultShapeDef();
        platformShape.baseMaterial.friction = 0.8f;
        platformShape.baseMaterial.tangentVelocity = new b3Vec3(2.0f, 0.0f, 0.0f);
        b3CreateHullShape(platform, platformShape, b3MakeBoxHull(10.0f, 0.25f, 2.0f).base);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull cube = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3BodyId focus = null;
        for (int i = 0; i < 5; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(-10.0f + 2.0f * i, 7.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            if (focus == null) {
                focus = body;
            }
            b3CreateHullShape(body, shapeDef, cube.base);
        }
        return new SampleScene("conveyor-belt", world, focus);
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
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
