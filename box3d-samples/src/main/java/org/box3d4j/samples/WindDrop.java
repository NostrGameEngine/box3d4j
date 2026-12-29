package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup and post-step aerodynamic force port of Shapes / Wind Drop. */
public final class WindDrop {
    private WindDrop() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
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
        SampleScene.StepHook afterStep = timeStep ->
            b3Shape_ApplyWind(shape, b3Vec3_zero, 1.0f, 4.0f, 10.0f, true);
        return new SampleScene("wind-drop", world, body, null, afterStep, java.util.List.of());
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef(); def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
