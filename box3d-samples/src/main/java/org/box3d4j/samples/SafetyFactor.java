package org.box3d4j.samples;

import org.box3d4j.*;
import java.util.List;
import static org.box3d4j.B3.*;

/**
 * Direct physics setup from current upstream Continuous / Safety Factor.
 */
public final class SafetyFactor {
    private SafetyFactor() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(def);
        b3WorldId world = b3CreateWorld(def);
        SampleGround.create(world, 20);
        b3BodyId focus = new b3BodyId();
        float[] settings = { 0.5f, 0.3f, 0.1f };
        Runnable launch = () -> {
            if (b3Body_IsValid(focus)) b3DestroyBody(focus);
            b3BodyDef body = b3DefaultBodyDef(); body.type = b3_dynamicBody;
            body.position = new b3Pos(0, settings[1] + settings[0], 0);
            body.safetyFactor = settings[2];
            b3BodyId id = b3CreateBody(world, body);
            focus.index1 = id.index1; focus.world0 = id.world0; focus.generation = id.generation;
            b3CreateHullShape(focus, b3DefaultShapeDef(), b3MakeCubeHull(settings[0]).base);
        };
        launch.run();
        return new SampleScene("safety-factor", world, focus, null,
            List.of(SampleControl.decimal("extent", "Extent", () -> settings[0],
                value -> { settings[0] = value; launch.run(); }, 0.01f, 2, 0.01f, 2),
                SampleControl.decimal("height", "Height", () -> settings[1],
                value -> { settings[1] = value; launch.run(); }, 0, 4, 0.05f, 2),
                SampleControl.decimal("safety-factor", "Safety Factor", () -> settings[2],
                value -> { settings[2] = value; launch.run(); }, 0.01f, 1, 0.01f, 2),
                SampleControl.action("launch", "Launch", launch)));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
