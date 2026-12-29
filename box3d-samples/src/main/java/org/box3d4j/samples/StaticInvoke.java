package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct setup, delayed creation and controls port of Shapes / Static Invoke. */
public final class StaticInvoke {
    private StaticInvoke() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 20.0f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.25f, 1.0f, 0.0f);
        b3BodyId dynamic = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = 0.2f;
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.5f);
        b3CreateSphereShape(dynamic, shapeDef, sphere);

        boolean[] invoke = {false};
        b3BodyId[] staticBody = {b3_nullBodyId};
        int[] stepCount = {0};
        Runnable createStatic = () -> createStatic(world, staticBody, invoke[0]);
        List<SampleControl> controls = List.of(
            SampleControl.toggle("invoke", "Invoke", () -> invoke[0], value -> invoke[0] = value),
            SampleControl.action("toggle-static", "Create / Destroy", () -> {
                if (b3Body_IsValid(staticBody[0])) {
                    b3DestroyBody(staticBody[0]);
                    staticBody[0] = b3_nullBodyId;
                } else {
                    createStatic.run();
                }
            })
        );
        SampleScene.StepHook afterStep = timeStep -> {
            ++stepCount[0];
            if (stepCount[0] == 20) createStatic.run();
        };
        return new SampleScene("static-invoke", world, dynamic, null, afterStep, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static void createStatic(b3WorldId world, b3BodyId[] body, boolean invoke) {
        if (b3Body_IsValid(body[0])) b3DestroyBody(body[0]);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 0.5f, 0.0f);
        body[0] = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.invokeContactCreation = invoke;
        b3CreateSphereShape(body[0], shapeDef, new b3Sphere(new b3Vec3(), 0.5f));
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef(); def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
