package org.box3d4j.samples;

import org.box3d4j.*;
import static org.box3d4j.B3.*;

/**
 * Direct physics setup from upstream Issues / Huge Box.
 */
public final class IssueHugeBox {
    private IssueHugeBox() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);

        SampleGround.create(world, 400);
        b3BodyDef body = b3DefaultBodyDef(); body.name = "cube"; body.type = b3_dynamicBody;
        body.position = new b3Pos(0, 100, 0);
        body.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.2f);
        b3BodyId focus = b3CreateBody(world, body);
        b3CreateHullShape(focus, b3DefaultShapeDef(), b3MakeCubeHull(100).base);
        return new SampleScene("issue-huge-box", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
