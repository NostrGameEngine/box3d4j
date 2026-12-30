package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from current upstream Issues / Restitution Overshoot.
 */
public final class IssueRestitutionOvershoot {
    private IssueRestitutionOvershoot() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        b3WorldId world = b3CreateWorld(def);
        b3BodyDef body = b3DefaultBodyDef();
        body.position = new b3Pos(0, -0.25f, 0);
        b3CreateHullShape(b3CreateBody(world, body), b3DefaultShapeDef(),
                b3MakeBoxHull(0.375f, 0.25f, 0.375f).base);
        body = b3DefaultBodyDef();
        body.type = b3_dynamicBody;
        body.position = new b3Pos(0, 10, 0);
        body.safetyFactor = 0.1f;
        b3BodyId focus = b3CreateBody(world, body);
        b3ShapeDef shape = b3DefaultShapeDef();
        shape.baseMaterial.restitution = 1;
        b3CreateHullShape(focus, shape, b3MakeCubeHull(0.5f).base);
        float[] peak = { 10 };
        return new SampleScene("issue-restitution-overshoot", world, focus, null,
                (float dt) -> peak[0] = b3MaxFloat(peak[0], (float) b3Body_GetPosition(focus).y),
                List.of(), true, null, (SampleOverlay.Sink sink) ->
                        sink.text(new b3Pos(0, 11, 0), "Peak height " + peak[0], b3_colorWhite));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
