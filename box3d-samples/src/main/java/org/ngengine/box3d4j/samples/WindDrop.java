package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyWind;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and post-step aerodynamic force port of Shapes / Wind Drop.
 */
public final class WindDrop {
    private WindDrop() {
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
        addGround(world, 15.0f);
        float radius = 0.1f;
        b3BoxHull box = b3MakeBoxHull(4.0f * radius, 0.1f * radius, 4.0f * radius);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.linearVelocity = new b3Vec3();
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.25f);
        bodyDef.gravityScale = 0.5f;
        bodyDef.position = new b3Pos(0.0f, 10.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3ShapeId shape = b3CreateHullShape(body, shapeDef, box.base);
        SampleScene.StepHook afterStep = (float timeStep) -> b3Shape_ApplyWind(shape, b3Vec3_zero, 1.0f, 4.0f,
                true);
        return new SampleScene("wind-drop", world, body, null, afterStep, java.util.List.of());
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
